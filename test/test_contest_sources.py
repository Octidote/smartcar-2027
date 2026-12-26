"""Offline tests for official page identification and pending-only retries."""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from subprocess import CompletedProcess
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import check_contest_sources as sources


class OfficialPages(unittest.TestCase):
    url = "https://zhuoqing.blog.csdn.net/article/details/171081574"
    parent = sources.FALLBACK + "171080032"
    page = ('<link rel="canonical" href="' + sources.FALLBACK + '171081574">'
            '<h1 id="articleContentId">Q&amp;A</h1><div id="content_views">'
            '<div>Rule 1</div><img src="https://i-blog.csdnimg.cn/1.png"></div>')

    def test_missing_end_and_wrong_article(self):
        self.assertIsNone(sources.inspect(self.page[:-6], "Q&A", self.url))
        self.assertIsNone(sources.inspect(self.page, "Q&A", self.parent))
        self.assertIsNone(sources.inspect(self.page, "Task", self.url))
        original = sources.inspect(self.page, "Q&A", self.url)
        self.assertNotEqual(original[1], sources.inspect(self.page.replace("Rule 1", "Rule 2"), "Q&A", self.url)[1])
        self.assertEqual(len(original[2]), 1)

    def test_linking_page_retry_and_id_filter(self):
        entry = dict(title="Q&A", url=self.url, linked_url=self.parent)
        task = dict(url=self.parent, references=[dict(kind="link", url=self.url)])
        fetch = sources.article_reader([entry], [entry, task])

        def response(cmd, **kwargs):
            self.assertEqual(sources.official_article_id(cmd[-1]), "171081574")
            if "--referer" not in cmd:
                return CompletedProcess(cmd, 22, b"")
            self.assertEqual(cmd[cmd.index("--referer") + 1], self.parent)
            return CompletedProcess(cmd, 0, self.page.encode())

        with patch.object(sources.subprocess, "run", side_effect=response) as requests, \
                patch.object(sources, "sleep"), ThreadPoolExecutor(1) as pool:
            result = sources.collect_pending(pool, fetch, [0], 3)
            self.assertEqual(requests.call_count, 3)
            self.assertEqual(result[0][:3], sources.inspect(self.page, "Q&A", self.url))

    def test_month_scoped_question_diffs(self):
        fragment = ('<h3>12月份</h3><table><tr><td>2</td><td>hello</td><td>yes</td></tr>'
                    '<tr><td>1</td><td>existing</td></tr></table>'
                    '<h3>11月份</h3><table><tr><td>1</td><td>old</td></tr></table>')
        def parse(value):
            return sources.inspect(self.page.replace("Rule 1",value),"Q&A",self.url,sections=True)
        a=parse(fragment)
        added='<tr><td>3</td><td>new</td></tr>'
        b=parse(fragment.replace("<tr>",added+"<tr>",1).replace("yes","no").replace("old","changed"))
        self.assertEqual(sources.section_changes(a[-1],b[-1]),
                         ['  m11/Q001 CHANGED','  m12/Q002 CHANGED','  m12/Q003 ADDED'])
        self.assertEqual(sources.section_changes(b[-1],a[-1])[-1],'  m12/Q003 REMOVED')
        entry=dict(revision_cst=a[0],text_sha256=a[1],references=a[2],section_sha256=a[3])
        self.assertEqual(sources.compare(entry,(*a[:3],self.url,a[3]))[0],0)
        status,details=sources.compare(entry,(*b[:3],self.url,b[3]))
        self.assertEqual(status,1)
        self.assertIn("m12/Q002 CHANGED",details)
        self.assertNotIn("m12/Q001",details)
        self.assertNotIn("hello",str(a[3]))
        dup=parse(fragment.replace("<tr><td>2", "<tr><td>1"))
        self.assertIn("m12/Q001#2",dup[-1])
        self.assertEqual(len(dup[-1]),len(a[-1]))

    def test_heading_diffs_and_boundary_only_changes(self):
        body = "<h3>First</h3>abc<h3>Second</h3>xyz"
        a = sources.inspect(self.page.replace("Rule 1",body),"Q&A",self.url,sections=True)
        b = sources.inspect(self.page.replace("Rule 1",body.replace("abc","abd")),"Q&A",self.url,sections=True)
        self.assertEqual(sources.section_changes(a[3],b[3]),["  section-01 CHANGED"])
        c = sources.inspect(self.page.replace("Rule 1",body.replace("<h3>Second</h3>","<p>Second</p>")),
                            "Q&A",self.url,sections=True)
        self.assertEqual(a[:3],c[:3])
        entry=dict(revision_cst=a[0],text_sha256=a[1],references=a[2],section_sha256=a[3])
        self.assertEqual(sources.compare(entry,(*c[:3],self.url,c[3]))[0],1)

    def test_image_changed_and_missing_are_distinct(self):
        issues = sources.compare_images({"a": "first", "b": "second"}, {"a": "changed", "b": None})
        self.assertEqual(issues, [(1, "IMAGE_CONTENT_CHANGED a"), (2, "IMAGE_UNVERIFIED b")])
