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
        self.identity_urls = []
        self.title_fragments = []
        self.heads = []
        self.rows = []
        self.row_start = None
        self.heading_start = None
        self.in_article_title = False

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if tag == 'link' and 'canonical' in (attrs.get('rel') or '').split():
            self.identity_urls.append(attrs.get('href'))
        if tag == 'meta' and attrs.get('property') == 'og:url':
            self.identity_urls.append(attrs.get('content'))
        if tag == 'h1' and attrs.get('id') == 'articleContentId':
            self.in_article_title = True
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
        if tag in ('h1','h2','h3','h4','h5','h6'):
            self.heading_start = len(self.fragments)
        if tag == 'tr':
            self.row_start = len(self.fragments)
        if tag == 'img':
            raw = attrs.get('data-src') or attrs.get('data-original') or attrs.get('src')
            self.references.append(('image', raw))
        elif tag == 'a':
            self.references.append(('link', attrs.get('href')))
        elif tag in ('iframe', 'video', 'source', 'embed', 'object'):
            self.references.append((tag, attrs.get('src') or attrs.get('data')))

    def handle_endtag(self, tag):
        if tag == 'h1':
            self.in_article_title = False
        if self.depth and tag in ('h1','h2','h3','h4','h5','h6') and self.heading_start is not None:
            self.heads.append((self.heading_start,len(self.fragments)))
            self.heading_start = None
        if self.depth and tag == 'tr' and self.row_start is not None:
            self.rows.append((self.row_start,len(self.fragments)))
            self.row_start = None
        if tag == 'div' and self.depth:
            self.depth -= 1

    def handle_data(self, data):
        if self.in_article_title and data.strip():
            self.title_fragments.append(' '.join(data.split()))
        if self.depth and data.strip():
            self.fragments.append(' '.join(data.split()))


def official_article_id(raw):
    url = urlsplit(raw or '')
    if url.scheme not in ('http', 'https'):
        return None
    paths = {
        'zhuoqing.blog.csdn.net': r'/article/details/(\d+)/?',
        'blog.csdn.net': r'/zhuoqingjoking97298/article/details/(\d+)/?',
    }
    match = re.fullmatch(paths.get(url.netloc.lower(), r'(?!)'), url.path)
    return match[1] if match else None


def section_hashes(parser, article_id):
    """Stable question keys per month. Never store the questions or answers."""
    groups = {}
    def add(name, fragments):
        if not fragments:
            return
        key = name
        occurrence = 1
        while key in groups:
            occurrence += 1
            key = f'{name}#{occurrence}'
        groups[key] = sha256(' '.join(fragments).encode('utf-8')).hexdigest()

    data = parser.fragments
    sections = [(0,0),*parser.heads]
    for index,(begin,heading_end) in enumerate(sections):
        end = sections[index+1][0] if index+1<len(sections) else len(data)
        heading = ''.join(data[begin:heading_end])
        month = re.fullmatch(r'([0-9]{1,2})月份?',heading) if article_id=='171081574' else None
        if month is None:
            add('intro' if not index else f'section-{index:02d}', data[begin:end])
            continue
        label = f'm{int(month[1]):02d}'
        other = []
        pos = begin
        for first,last in parser.rows:
            if not (begin<=first<last<=end and re.fullmatch(r'[0-9]{1,5}',data[first])):
                continue
            other.extend(data[pos:first])
            add(f'{label}/Q{int(data[first]):03d}',data[first:last])
            pos = last
        add(label+'/other',other+data[pos:end])
    return groups


def section_changes(before, after):
    if not before or not after:
        return []
    return [f'  {key} '+('ADDED' if key not in before else 'REMOVED' if key not in after else 'CHANGED')
            for key in sorted(before.keys()|after.keys()) if before.get(key)!=after.get(key)]


def inspect(page, expected_title, base_url, *, sections=False):
    parser = ArticleBody()
    parser.feed(page)
    body = ' '.join(parser.fragments)
    article_id = official_article_id(base_url)
    if (parser.depth or not body or expected_title not in ' '.join(parser.title_fragments) or article_id is None or
            not parser.identity_urls or any(official_article_id(raw) != article_id for raw in parser.identity_urls)):
        return None
    stamp = TIMESTAMP.search(page)
    references = [{'kind': kind, 'url': url} for kind, raw in parser.references
                  if (url := normalize_reference(base_url, raw)) is not None]
    if any(kind == 'image' and normalize_reference(base_url, raw) is None for kind, raw in parser.references):
        return None
    row = parser.revision or (stamp[0] if stamp else None), sha256(body.encode('utf-8')).hexdigest(), references
    return (*row, section_hashes(parser,article_id)) if sections else row


def observe(entry, parent=None):
    article_id = official_article_id(entry['url'])
    if not article_id:
        return None
    candidates = (entry['url'], entry.get('linked_url'), FALLBACK + article_id,
                  'https://zhuoqing.blog.csdn.net/article/details/' + article_id)
    context = ['--referer', parent] if parent and official_article_id(parent) else []
    for url in dict.fromkeys(url for url in candidates if url):
        if official_article_id(url) != article_id:
            continue
        try:
            response = subprocess.run(['curl', '-fsSL', '--max-time', '8', *context, '-A', USER_AGENT, url],
                                      capture_output=True, timeout=10)
        except (OSError, subprocess.TimeoutExpired):
            continue
        if response.returncode:
            continue
        try:
            page = response.stdout.decode('utf-8-sig')
        except UnicodeDecodeError:
            continue
        observed = inspect(page, entry['title'], entry['url'],sections=True)
        if observed is not None:
            return (*observed[:3],url,observed[3])
    return None


def article_reader(entries, sources):
    """Retry via the public page that links to this article, when available."""
    parents = {}
    for source in sources:
        for ref in source.get('references', ()):
            if ref['kind'] == 'link':
                target = official_article_id(ref['url'])
                if target and target != official_article_id(source['url']):
                    parents.setdefault(target, source['url'])
    attempted = set()

    def read(index):
        entry = entries[index]
        parent = parents.get(official_article_id(entry['url'])) if index in attempted else None
        attempted.add(index)
        return observe(entry, parent)

    return read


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
    revision, digest, references, url = observed[:4]
    sections = observed[4] if len(observed)>4 else {}
    changed_parts = section_changes(entry.get('section_sha256'), sections)
    text_changed = revision != entry['revision_cst'] or digest != entry['text_sha256']
    references_changed = references != entry.get('references')
    detail = f'{revision or "unknown time"}  {digest}  {len(references)} references  {url}'
    if text_changed:
        detail += '  TEXT_OR_REVISION_CHANGED'
    if changed_parts:
        detail += '\n'+'\n'.join(changed_parts)
    if references_changed:
        detail += '  REFERENCES_CHANGED'
        old = {(ref['kind'], ref['url']) for ref in entry.get('references', [])}
        new = {(ref['kind'], ref['url']) for ref in references}
        changes = [*(f'  - {kind} {target}' for kind, target in sorted(old - new)),
                   *(f'  + {kind} {target}' for kind, target in sorted(new - old))]
        if changes:
            detail += '\n' + '\n'.join(changes)
    return int(text_changed or references_changed or bool(changed_parts)), detail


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
    if response.returncode:
        return None
    return image_bytes_digest(response.stdout)


def image_bytes_digest(body):
    if len(body) > IMAGE_LIMIT_BYTES:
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
                        help='Compare an official article saved locally as HTML. Repeat for multiple articles.')
    parser.add_argument('--saved-image', action='append', nargs=2, metavar=('ORIGINAL_URL', 'FILE'), default=[],
                        help='Compare a local copy of a referenced image by its original URL. Requires --saved-html.')
    parser.add_argument('--article', action='append', metavar='ARTICLE_ID',
                        help='Check only the specified article ID; repeat to select more than one')
    parser.add_argument('--attempts', type=int, default=3,
                        help='Total attempts for each still-unverified article or image (default: 3)')
    args = parser.parse_args()
    if not 1 <= args.attempts <= 5:
        parser.error('--attempts must be between 1 and 5')
    if args.saved_image and (not args.saved_html or args.text_only):
        parser.error('--saved-image requires --saved-html and image verification')
    baseline = json.loads(BASELINE.read_text(encoding='utf-8'))
    articles = {entry['url'].rsplit('/', 1)[1]: entry for entry in baseline}
    selected = args.article or ([article for article, _ in args.saved_html] if args.saved_html else list(articles))
    if len(selected) != len(set(selected)) or set(selected) - articles.keys():
        parser.error('Article selection contains an unknown or repeated ID')
    baseline = [articles[article] for article in selected]
    statuses = ('MATCH', 'REVIEW', 'UNVERIFIED')
    if args.saved_html:
        saved = {}
        for article_id, path in args.saved_html:
            if article_id not in selected or article_id in saved:
                parser.error(f'Unselected or repeated saved article ID: {article_id}')
            try:
                entry = articles[article_id]
                archive = Path(path).read_text(encoding='utf-8-sig')
                row = inspect(archive, entry['title'], entry['url'], sections=True)
                saved[article_id] = (*row[:3],str(Path(path)),row[3]) if row is not None else None
            except (OSError, UnicodeError) as error:
                parser.error(f'{article_id}: {error}')
        observed = [saved.get(entry['url'].rsplit('/', 1)[1]) for entry in baseline]
    else:
        with ThreadPoolExecutor(max_workers=len(baseline)) as pool:
            article_results = collect_pending(pool, article_reader(baseline, articles.values()), range(len(baseline)),
                                              args.attempts)
        observed = list(article_results.values())
    urls_per_article = [image_urls(record[2]) if record is not None else set() for record in observed]
    all_images = sorted(set().union(*urls_per_article))
    image_digests = {}
    if args.saved_html and not args.text_only:
        for original_url, path in args.saved_image:
            normalized = normalize_reference('', original_url)
            url = urlsplit(normalized or '')._replace(fragment='').geturl()
            if url not in all_images or url in image_digests:
                parser.error(f'Unreferenced or repeated saved image URL: {url}')
            try:
                with Path(path).open('rb') as stream:
                    image_digests[url] = image_bytes_digest(stream.read(IMAGE_LIMIT_BYTES + 1))
            except OSError as error:
                parser.error(str(error))
    elif all_images and not args.text_only:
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
        item = {**entry, 'revision_cst':record[0], 'text_sha256':record[1],
                'references':record[2], 'section_sha256':record[4]}
        if args.text_only:
            code = text_code
            label = f'SAVED_{statuses[code]}' if args.saved_html else statuses[code]
            print(f'{label}  {article_id}  {details}  (images skipped)')
            item.pop('image_sha256', None)
        else:
            current = {url: image_digests.get(url) for url in sorted(urls)}
            issues = compare_images(entry.get('image_sha256', {}), current)
            changed = text_code == 1 or any(status == 1 for status, _ in issues)
            unverified = any(status == 2 for status, _ in issues)
            code = int(changed) | (2 if unverified else 0)
            label = 'REVIEW+UNVERIFIED' if code == 3 else statuses[code]
            if args.saved_html:
                label = f'SAVED_{label}'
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
