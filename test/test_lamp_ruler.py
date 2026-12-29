"""Audit the vector coordinates and the crosshairs of all three sheets."""
from pathlib import Path
import unittest

try:
    from pypdf import PdfReader
except ImportError:
    PdfReader = None


@unittest.skipUnless(PdfReader, 'pypdf needed to inspect the target geometry')
class LampRuler(unittest.TestCase):
    def test_marks(self):
        path = Path(__file__).resolve().parents[1] / 'hardware/结构/过灯侧拍标尺.pdf'
        doc = PdfReader(path)
        self.assertEqual(len(doc.pages),3)
        for page,targets,seams in zip(doc.pages, [
            [(48.5,30),(48.5,180),(218.5,75)], [],
            [(248.5,30),(248.5,180),(78.5,135)]
        ], [[273.5],[23.5,273.5],[23.5]]):
            self.assertAlmostEqual(float(page.mediabox.width)*25.4/72,297,places=3)
            self.assertAlmostEqual(float(page.mediabox.height)*25.4/72,210,places=3)
            self.assertIn('硅基彼岸',page.extract_text())
            lines=set()
            start=None
            for coords,tag in page.get_contents().operations:
                if tag in (b'm', b'l'):
                    end=tuple(round(float(n)*25.4/72,3) for n in coords)
                    if tag==b'l' and start:
                        lines.add(start+end)
                    start=end
            for u,z in targets:
                self.assertIn((u-5,z,u+5,z),lines)
                self.assertIn((u,z-5,u,z+5),lines)
            for u in seams:
                for z in [55,155]:
                    self.assertIn((u-7,z,u+7,z),lines)
                    self.assertIn((u,z-7,u,z+7),lines)
            self.assertEqual(sum(c-a==100 and b==d for a,b,c,d in lines),1)
            self.assertEqual(sum(d-b==100 and a==c for a,b,c,d in lines),1)
