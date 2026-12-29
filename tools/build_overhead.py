"""Build the offline overhead motion capture app."""
from pathlib import Path
import argparse

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent / 'hardware/结构'
PAGE = ROOT / '俯拍转向.html'


def chunk(path, tag, end):
    page = path.read_text('utf8')
    if page.count(tag) != 1:
        raise ValueError(path)
    return page.split(tag, 1)[1].split(end, 1)[0]


def render():
    s = (HERE / 'overhead.html.in').read_text('utf8')
    parts = {'GEOM': chunk(ROOT / 'PCB2倾角试样/侧拍取点.html', '<script id="geometry">', '</script>'),
             'STYLE': chunk(HERE / 'head_balance.html.in', '<style>', '</style>')}
    for key, file in [('RIM', 'lamp_outline'), ('ENGINE', 'overhead'), ('UI', 'overhead_ui')]:
        parts[key] = (HERE / (file + '.js')).read_text('utf8')
    for key, value in parts.items():
        symbol = '@@' + key + '@@'
        if s.count(symbol) != 1 or '</script' in value.lower() or '</style' in value.lower():
            raise ValueError(key)
        s = s.replace(symbol, value)
    return s.encode('utf8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    page = render()
    if args.check:
        if PAGE.read_bytes() != page:
            parser.error('Regenerate the overhead worksheet')
    else:
        PAGE.write_bytes(page)
    print(PAGE.name, len(page))
