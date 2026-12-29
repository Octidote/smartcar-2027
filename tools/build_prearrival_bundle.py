"""Build offline PCB2 field and engineering ZIPs from the pinned original package and a file list."""
from argparse import ArgumentParser
from contextlib import ExitStack
from hashlib import sha256
import html
import json
from pathlib import Path, PurePosixPath
import posixpath
import re
import subprocess
from tempfile import TemporaryDirectory
from urllib.parse import unquote, urlsplit
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

from verify_bringup_bundle import MANIFEST, verify_archive

ROOT = Path(__file__).resolve().parents[1]
PREVIOUS = '硅基彼岸-首轮联调包.zip'
PREVIOUS_HASH = 'c314e6a16b8cadd9fa943896287d5182625167d9042fc2130444bc9bd372dbe4'
BOARD = 'hardware/PCB/PCB2-单路透光打样/'
BOARD_HASH = '3546ba2c65a70acb576afc82f7749635e22f9adc5d179a9337652e6c2909b84e'
GUIDE = '先看这里.html'
FULL_NAME = '硅基彼岸-到货前联调包-1229B.zip'
LITE_NAME = '硅基彼岸-PCB2到货实测-1228.zip'
EXTRAS = 'tools/prearrival_files.txt'
PREVIOUS_ONLY = {f'hardware/PCB/Gerber核对/PCB{i}.zip' for i in range(1, 5)} | {
    'test/五灯定位误差敏感性.csv', 'test/五灯头部随动敏感性.csv', 'test/五灯顺序电脑回归.csv'}
LITE = {GUIDE, '工作记录/温大-报名与借用.md', 'tools/verify_bringup_bundle.py',
        'hardware/BOM/PCB2单路与球壳透光核价.html', 'hardware/BOM/PCB2单路模拟首焊.csv',
        'hardware/结构/过灯侧拍标尺.pdf','hardware/结构/过灯侧拍.html','hardware/结构/过灯侧拍.md',
        'test/pcb2-shift.csv'} | {BOARD + name for name in (
            'PCB2首件卡.pdf', 'PCB2首件助手.html', 'PCB2分步备料.csv', '到货先读.md', '原版接线.html',
            '视野与压灯.md', '球外视野检查.html', '灯面遮挡检查.html', '压灯距离记录.html')}
HTML_LINK = re.compile(r'<a\b[^<>]*?\bhref="([^"]*)"[^<>]*>(.*?)</a>', re.I | re.S)
RESOURCE = re.compile(r'<(?:img|script|iframe|source)\b[^<>]*?\bsrc="([^"]*)"', re.I)
MD_LINK = re.compile(r'(?<!!)\[([^\]\n]+)\]\(([^)\n]*)\)')
ARCHIVE_DOCS = {'hardware/PCB/' + file for file in ('参赛制板核对.md', '双路电机功率板.md', '头部光电前端.md')}


def extra_files():
    names = (ROOT / EXTRAS).read_text(encoding='utf-8').splitlines()
    if sorted(set(names)) != names:
        raise ValueError('Duplicate or unsorted file list')
    for name in names:
        path = PurePosixPath(name)
        if (not name or path.is_absolute() or path.as_posix() != name or '..' in path.parts or
                any(c in name for c in '\\:') or any(p.startswith('.') for p in path.parts) or
                any(key in name for key in ('嘉立创核价记录', 'secrets.', '.local', 'node_modules')) or
                name != GUIDE and path.parts[0] not in
                {'hardware', 'tools', 'test', 'firmware', '工作记录', '决策记录'}):
            raise ValueError(f'Invalid bundle source {name}')
    return set(names)


def target(name, raw):
    parsed = urlsplit(html.unescape(raw))
    if parsed.scheme in ('https', 'http', 'data'):
        return None
    if not parsed.path and not parsed.netloc and not parsed.scheme:
        return name
    dest = posixpath.normpath(posixpath.join(posixpath.dirname(name), unquote(parsed.path)))
    if (parsed.scheme or parsed.netloc or dest.startswith(('/', '../')) or dest == '..'
            or '\\' in dest or ':' in dest):
        raise ValueError(f'Invalid link {name} → {raw}')
    return dest


def check_guide(text):
    """Keep the three first-article actions distinct in every edition."""
    bar = re.search(r'<div class="tools">(.*?)</div>', text, re.S)
    expected = [
        (BOARD + 'PCB2首件助手.html', '打开首件助手　↗'),
        (BOARD + '原版接线.html', '翻面找接线孔'),
        (BOARD + 'PCB2首件卡.pdf', '打印四页首件卡'),
    ]
    if not bar or HTML_LINK.findall(bar[1]) != expected or bar[1].count('<a ') != len(expected):
        raise ValueError('Check the three PCB2 home buttons')
    pages = dict(re.findall(r'<template id="template-([^"]+)">(.*?)</template>', text, re.S))
    for href, _ in HTML_LINK.findall(text):
        if not href.startswith('#') or href in ('#home', '#library'):
            continue
        page, _, section = unquote(href[1:]).partition('/')
        if page not in pages or (section and f'id="{section}"' not in pages[page]):
            raise ValueError(f'Unknown guide section {href}')


def format_links(name, data, destinations, lite):
    """Keep the development tree intact. Label links to omitted material only in copied guides."""
    if not name.endswith(('.md', '.html')):
        return data
    text = data.decode('utf-8')
    markup = name.endswith('.md')

    def link(match):
        url, label = match.groups()[::-1] if markup else match.groups()
        dest = target(name, url)
        if dest is None or dest in destinations:
            return match[0]
        if lite and name != GUIDE:
            return label + '（见联调包）'
        if name in ARCHIVE_DOCS and dest.endswith(('.eprj2', '四板首件核对包.zip')):
            return label + '（原工程存档）'
        raise ValueError(f'Missing document {name} → {dest}')

    text = (MD_LINK if markup else HTML_LINK).sub(link, text)
    if not markup:
        for url in RESOURCE.findall(text):
            if not url.startswith('data:') and target(name, url) not in destinations:
                raise ValueError(f'Missing offline asset {name} → {url[:100]}')
    return text.encode('utf-8')


def local_bytes(name):
    p = ROOT / name
    if not p.resolve(strict=True).is_relative_to(ROOT) or p.is_symlink():
        raise ValueError(f'Outside working tree {name}')
    return p.read_bytes()


def check(archive):
    report = verify_archive(archive)
    if report['expected_files'] != report['matching_files'] or report['unlisted_archive_files']:
        raise ValueError(report)
    return report['matching_files']


def write_zip(path, names, old, lite):
    edition = 'lite' if lite else 'full'
    day = 28 if lite else 29
    guide = subprocess.check_output(['node', 'tools/build_prearrival_index.js', '--emit', edition], cwd=ROOT)
    files = {}
    destinations = names | {str(d) for f in names for d in PurePosixPath(f).parents}
    if len({n.casefold() for n in names}) != len(names):
        raise ValueError('Name collision')
    with ZipFile(path, 'x') as out:
        def add(name, content):
            info = ZipInfo(name, date_time=(2026, 12, day, 0, 0, 0))
            info.create_system = 3
            info.external_attr = 0o100644 << 16
            out.writestr(info, content, compress_type=ZIP_DEFLATED, compresslevel=6)

        for name in sorted(names):
            if name in PREVIOUS_ONLY:
                raw = old.read(name)
            elif name == GUIDE:
                raw = guide
            else:
                raw = local_bytes(name)
                if lite and name.endswith(('.csv', '.md', '.py', '.html')):
                    raw = raw.replace(b'\r\n', b'\n')
            body = format_links(name, raw, destinations, lite)
            if name == GUIDE:
                check_guide(body.decode('utf-8'))
            files[name] = sha256(body).hexdigest()
            add(name, body)
        info = {'format': 1, 'date': f'2026-12-{day:02d}', 'entry': GUIDE,
                'kit': 'field' if lite else 'engineering', 'pcb2_sha256': BOARD_HASH, 'files': files}
        add(MANIFEST, (json.dumps(info, ensure_ascii=False, indent=2) + '\n').encode())
    with ZipFile(path) as z:
        if check(z) != len(names):
            raise ValueError('Incorrect file count')
    return sha256(path.read_bytes()).hexdigest()


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='compare with existing packages')
    parser.add_argument('--lite', action='store_true', help='build only the field kit from a source checkout')
    args = parser.parse_args()
    if sha256(local_bytes(BOARD + 'PCB2.zip')).hexdigest() != BOARD_HASH:
        parser.error('Reference PCB2 changed')
    subprocess.run(['node', 'tools/build_prearrival_index.js', '--check'], cwd=ROOT, check=True)
    check_guide(local_bytes(GUIDE).decode('utf-8'))
    with ExitStack() as stack:
        old = None
        outputs = {LITE_NAME: LITE}
        if not args.lite:
            if not (ROOT / PREVIOUS).is_file() or sha256(local_bytes(PREVIOUS)).hexdigest() != PREVIOUS_HASH:
                parser.error('Missing or changed reference archive. Use --lite in a source checkout.')
            old = stack.enter_context(ZipFile(ROOT / PREVIOUS))
            check(old)
            baseline = set(old.namelist()) - {MANIFEST}
            new = extra_files()
            if new & baseline or not PREVIOUS_ONLY <= baseline or not LITE <= (baseline | new):
                raise ValueError('Check the baseline and extra file list')
            outputs[FULL_NAME] = baseline | new
        (ROOT / 'tmp').mkdir(exist_ok=True)
        temp = stack.enter_context(TemporaryDirectory(dir=ROOT / 'tmp'))
        for name, names in outputs.items():
            digest = write_zip(Path(temp) / name, names, old, name == LITE_NAME)
            if args.check and digest != sha256(local_bytes(name)).hexdigest():
                raise ValueError(f'Stale {name}')
            print(f'{name}: {len(names)} files, sha256 {digest}')
        if not args.check:
            for name in outputs:
                (Path(temp) / name).replace(ROOT / name)


if __name__ == '__main__':
    main()
