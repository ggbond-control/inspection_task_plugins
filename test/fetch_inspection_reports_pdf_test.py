"""Optional PDF integration checks; run in the environment from requirements-pdf.txt."""

import contextlib
import importlib.util
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from fetch_inspection_reports_test import fetch


PDF_AVAILABLE = all(importlib.util.find_spec(name) for name in ("markdown", "weasyprint", "pypdf"))


@unittest.skipUnless(PDF_AVAILABLE, "Optional Markdown, WeasyPrint and pypdf required")
class InspectionReportPDFTest(unittest.TestCase):
    def setUp(self):
        from PIL import Image
        self.temporary = tempfile.TemporaryDirectory(prefix="pdf reports '")
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name)
        self.markdown = self.directory / "巡检报告.md"
        Image.new("RGB", (320, 180), "#346789").save(self.directory / "现场 图片.jpg")

    def convert(self, text):
        self.markdown.write_text(text, encoding="utf-8")
        with contextlib.redirect_stdout(io.StringIO()):
            return fetch.convert_pdf(self.markdown)

    def test_chinese_tables_raw_html_and_markdown_images_are_embedded(self):
        from pypdf import PdfReader
        text = ('# 巡检报告\n\n| 项目 | 内容 |\n|---|---|\n| 状态 | 已完成 |\n\n'
                '## 事件明细\n\n| 序号 | 识别结果 | 描述 |\n|---|---|---|\n'
                '| 1 | 电缆破损 | 现场图片<br><img src="现场%20图片.jpg" width="240"> |\n\n'
                '![算法结果](现场%20图片.jpg)\n')
        pdf = self.convert(text)
        self.assertEqual(pdf, self.markdown.with_suffix(".pdf"))
        self.assertEqual(self.markdown.read_text(encoding="utf-8"), text)
        reader = PdfReader(pdf)
        extracted = "".join(page.extract_text() for page in reader.pages)
        for expected in ("巡检报告", "已完成", "电缆破损", "识别结果", "第 1 / 1 页"):
            self.assertIn(expected, extracted)
        self.assertTrue(any(list(page.images) for page in reader.pages))

    def test_http_image_becomes_link_without_network_request(self):
        import weasyprint
        from pypdf import PdfReader
        with patch.object(weasyprint, "default_url_fetcher", wraps=weasyprint.default_url_fetcher) as fetcher:
            pdf = self.convert('# 巡检\n\n<img src="https://example.invalid/image.jpg" alt="远程截图">')
        fetcher.assert_not_called()
        page = PdfReader(pdf).pages[0]
        self.assertIn("远程图片", page.extract_text())
        self.assertTrue(any(item.get_object().get("/A", {}).get("/URI") ==
                            "https://example.invalid/image.jpg" for item in page.get("/Annots", [])))

    def test_missing_or_corrupt_image_preserves_previous_pdf(self):
        previous = self.convert("# 原报告")
        original_bytes = previous.read_bytes()
        for image in ("missing.jpg", "broken.jpg"):
            (self.directory / "broken.jpg").write_bytes(b"invalid image")
            self.markdown.write_text(f'![现场]({image})', encoding="utf-8")
            with self.subTest(image=image), self.assertRaisesRegex(RuntimeError, "图片"):
                fetch.convert_pdf(self.markdown)
            self.assertEqual(previous.read_bytes(), original_bytes)
            self.assertFalse(list(self.directory.glob(".pdf-*")))

    def test_other_network_resources_are_blocked_and_not_published(self):
        import weasyprint
        pdf = self.convert("# 原报告")
        previous = pdf.read_bytes()
        self.markdown.write_text('<link rel="stylesheet" href="https://example.invalid/style.css">',
                                 encoding="utf-8")
        with patch.object(weasyprint, "default_url_fetcher") as fetcher, \
                self.assertRaisesRegex(RuntimeError, "禁止联网"):
            fetch.convert_pdf(self.markdown)
        fetcher.assert_not_called()
        self.assertEqual(pdf.read_bytes(), previous)

    def test_renderer_failure_cleans_temporary_file_and_preserves_previous_pdf(self):
        pdf = self.convert("# 原报告")
        previous = pdf.read_bytes()
        def failed_write(html, target, **kwargs):
            Path(target).write_bytes(b"partial pdf")
            raise ValueError("render failed")
        with patch("weasyprint.HTML.write_pdf", new=failed_write), \
                self.assertRaisesRegex(RuntimeError, "render failed"):
            fetch.convert_pdf(self.markdown)
        self.assertEqual(pdf.read_bytes(), previous)
        self.assertFalse(list(self.directory.glob(".pdf-*")))

    def test_multi_page_table_keeps_rows_and_repeats_header(self):
        from pypdf import PdfReader
        rows = "\n".join(f"| 记录{i:03d} | 巡检任务完成 |" for i in range(120))
        pdf = self.convert("# 巡检报告\n\n| 时间 | 说明 |\n|---|---|\n" + rows)
        reader = PdfReader(pdf)
        self.assertGreater(len(reader.pages), 1)
        text = "".join(page.extract_text() for page in reader.pages)
        for i in range(120):
            self.assertIn(f"记录{i:03d}", text)
        for page in reader.pages:
            self.assertIn("说明", page.extract_text())
            self.assertAlmostEqual(float(page.mediabox.width), 595.28, delta=1)


if __name__ == "__main__":
    unittest.main()
