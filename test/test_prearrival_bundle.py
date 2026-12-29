"""Offline navigation and separation of the PCB2 bench copy from production originals."""
from pathlib import Path
import re
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
import build_prearrival_bundle as package


class FieldGuide(unittest.TestCase):
    def test_small_has_no_manufacturing_files(self):
        self.assertTrue(package.LITE <= package.extra_files() | {
            'tools/verify_bringup_bundle.py', 'hardware/BOM/PCB2单路模拟首焊.csv'})
        self.assertFalse(any(name.endswith(('.zip', '.bin', '.elf', '.eprj2', '.epro2'))
                             for name in package.LITE))
        self.assertTrue(all((ROOT / name).is_file() for name in package.LITE))
        self.assertEqual(sum(name.endswith('.html') for name in package.LITE), 8)

    def test_engineering_documents(self):
        text = (ROOT / package.GUIDE).read_text(encoding='utf-8')
        for name in ('motor', 'guard', 'defense', 'state', 'cross'):
            self.assertIn(f'href="#doc-{name}"', text)
            self.assertIn(f'id="template-doc-{name}"', text)
        for file in ('工作记录/答辩准备/珠走玉盘设计答辩-实测前.pptx',
                     '工作记录/答辩准备/珠走玉盘技术报告-实测前.docx',
                     '工作记录/答辩准备/实测记录单.pdf', 'hardware/结构/电机配重与滚动核对.html',
                     'hardware/结构/限流与过灯验证.html', 'hardware/结构/传动后移试样/过灯与反光片纸样.svg'):
            self.assertIn(file, package.extra_files())
            self.assertNotIn(file, package.LITE)
            self.assertIn(f'href="{file}"', text)
            self.assertTrue((ROOT / file).is_file())

    def test_unpowered_drive_fixtures(self):
        guide = (ROOT / package.GUIDE).read_text(encoding="utf8")
        folder = ROOT / "hardware/结构/传动后移试样"
        files = set()
        for page in ("README.md", "电机与配重.md"):
            for rel in re.findall(r'\]\(([^)]+\.stl)\)', (folder / page).read_text(encoding="utf8")):
                path = (folder / rel).resolve()
                file = path.relative_to(ROOT).as_posix()
                self.assertTrue(path.is_file(), file)
                self.assertTrue(f'href="{file}"' in guide, file)
                self.assertNotIn(file, package.LITE)
                files.add(file)
        self.assertGreaterEqual(len(files), 19)
        self.assertTrue('电机配重与滚动核对.html#coast' in guide)

    def test_entry_actions(self):
        text = (ROOT / package.GUIDE).read_text(encoding='utf-8')
        package.check_guide(text)
        for bad in ('<a href="PCB2首件卡.pdf">打印</a>原版接线.html', 'PCB2首件卡.pdf', ''):
            with self.subTest(bad=bad), self.assertRaisesRegex(ValueError, 'home buttons'):
                package.check_guide(text.replace('原版接线.html', bad, 1))

    def test_document_routes(self):
        text = (ROOT / package.GUIDE).read_text(encoding='utf-8')
        for href in ('#doc-nothing', '#doc-first/h-missing'):
            with self.subTest(href=href), self.assertRaisesRegex(ValueError, 'Unknown guide section'):
                package.check_guide(text + f'<a href="{href}">Bad anchor</a>')

    def test_links_preserved(self):
        data = '<a href="报告%20a.csv">CSV</a><a href="#abc">a</a><a href="https://example.org/">b</a>'.encode()
        self.assertEqual(package.format_links('a/b.html', data,
                         {'a/报告 a.csv', 'a/b.html'}, False), data)
        raw = '[卡片](../b.pdf) [官网](https://example.org/)'.encode()
        self.assertEqual(package.format_links('a/d.md', raw, {'b.pdf'}, False), raw)

    def test_missing_files(self):
        data = '<p><a href="旧稿.md">过往版本</a></p>'.encode()
        self.assertNotIn(b'href=', package.format_links('a.html', data, set(), True))
        with self.assertRaisesRegex(ValueError, 'Missing document'):
            package.format_links('a.html', data, set(), False)
        with self.assertRaisesRegex(ValueError, 'Missing document'):
            package.format_links(package.GUIDE, data, set(), True)
        with self.assertRaisesRegex(ValueError, 'Missing offline asset'):
            package.format_links('a.html', b'<img src="missing.png">', set(), True)

    def test_keep_local_paths_relative(self):
        for href in ('../secret', '//host/no', 'C:/user', 'file:///x', '%2e%2e/private', '%2Flocal'):
            with self.subTest(href=href), self.assertRaises(ValueError):
                package.target('a.html', href)


if __name__ == '__main__':
    unittest.main()
