#!/usr/bin/env python3
"""Fetch inspection reports over SSH/SCP and optionally render local PDFs; no ROS."""

import argparse
import getpass
from html.parser import HTMLParser
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
from urllib.parse import unquote, urljoin, urlsplit
import xml.etree.ElementTree as ET


# Run the same scanner remotely and in the local fixture tests.
REMOTE_SCAN = r'''
import json
from pathlib import Path
import re
import sys

root = Path(sys.argv[1]).expanduser().resolve()
if not root.is_dir():
    sys.exit("Report directory does not exist: " + str(root))
reports = []
skipped = 0
for directory in root.glob("inspection_*"):
    match = re.fullmatch(r"inspection_(\d{8}_\d{6})-[A-Za-z0-9_-]+", directory.name)
    if not match or directory.is_symlink() or not directory.is_dir():
        continue
    try:
        markdown = directory / (directory.name + ".md")
        summary = json.loads((directory / "summary.json").read_text(encoding="utf-8"))
        state = summary.get("state")
        if not markdown.is_file() or markdown.stat().st_size == 0 or state not in (
                "COMPLETED", "FAILED", "CANCELLED"):
            skipped += 1
            continue
    except (OSError, ValueError, AttributeError):
        skipped += 1
        continue
    reports.append({"name": directory.name, "time": match.group(1), "state": state})
reports.sort(key=lambda report: (report["time"], report["name"]), reverse=True)
print(json.dumps({"root": str(root), "reports": reports, "skipped": skipped}))
'''


class Remote:
    def __init__(self, host, user, port):
        self.target = f"{user}@{host}"
        self.scp_target = f"{user}@[{host}]" if ":" in host else self.target
        self.port = str(port)
        self.password = os.environ.get("SSH_PASSWORD")

    def run(self, program, arguments, capture=False):
        options = ["-o", "ConnectTimeout=10", "-o", "StrictHostKeyChecking=accept-new",
                   "-o", "ServerAliveInterval=15", "-o", "ServerAliveCountMax=3",
                   "-o", "NumberOfPasswordPrompts=1",
                   "-o", "BatchMode=no" if self.password is not None else "BatchMode=yes"]
        command = [program, "-p" if program == "ssh" else "-P", self.port, *options, *arguments]
        environment = os.environ.copy()
        environment.pop("SSH_PASSWORD", None)
        if self.password is not None:
            if not shutil.which("sshpass"):
                raise RuntimeError("密码登录需要 sshpass，请安装 sshpass 或配置 SSH 密钥。")
            environment["SSHPASS"] = self.password
            command = ["sshpass", "-e", *command]
        return subprocess.run(command, stdin=subprocess.DEVNULL, env=environment,
                              capture_output=capture, text=True, check=False)

    def scan(self, remote_dir):
        command = shlex.join(["python3", "-c", REMOTE_SCAN, remote_dir])
        result = self.run("ssh", [self.target, command], capture=True)
        if (result.returncode == 255 and self.password is None
                and "Permission denied" in result.stderr):
            if not sys.stdin.isatty():
                raise RuntimeError("SSH 密钥认证失败；请在终端输入密码，或设置 SSH_PASSWORD 环境变量。")
            self.password = getpass.getpass(f"{self.target} 密码: ")
            result = self.run("ssh", [self.target, command], capture=True)
        if result.returncode:
            raise RuntimeError("远程查询失败: " + result.stderr.strip())
        return json.loads(result.stdout)

    def copy(self, remote_path, local_directory):
        result = self.run("scp", ["-r", "--", f"{self.scp_target}:{remote_path}", str(local_directory)])
        if result.returncode:
            raise RuntimeError(f"下载失败（scp 退出码 {result.returncode}）: {remote_path}")


def select_reports(reports, offset, count):
    if offset >= len(reports):
        raise RuntimeError(f"没有可选报告：共 {len(reports)} 份，offset={offset}。")
    return reports[offset:offset + count]


def validate_report(directory):
    markdown = directory / (directory.name + ".md")
    summary = directory / "summary.json"
    if not markdown.is_file() or markdown.stat().st_size == 0 or not summary.is_file():
        raise RuntimeError(f"报告不完整: {directory}")
    data = json.loads(summary.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or data.get("state") not in (
            "COMPLETED", "FAILED", "CANCELLED"):
        raise RuntimeError(f"报告没有终态: {summary}")
    return markdown


def download_report(remote, remote_root, report, output):
    destination = output / report["name"]
    if destination.exists():
        markdown = validate_report(destination)
        print(f"已存在，跳过: {markdown}")
        return markdown
    output.mkdir(parents=True, exist_ok=True)
    # Keep an interrupted transfer out of the final destination. Clean up on failure.
    with tempfile.TemporaryDirectory(prefix=".fetch-", dir=output) as temporary:
        staging = Path(temporary)
        remote.copy(f"{remote_root}/{report['name']}", staging)
        downloaded = staging / report["name"]
        validate_report(downloaded)
        downloaded.rename(destination)
    markdown = destination / (report["name"] + ".md")
    print(f"已下载: {markdown}")
    return markdown


class ReportHTML(HTMLParser):
    """Small DOM for Markdown output, including its raw HTML image tags."""

    VOID_TAGS = {"area", "base", "br", "col", "embed", "hr", "img", "input",
                 "link", "meta", "param", "source", "track", "wbr"}

    def __init__(self, html):
        super().__init__(convert_charrefs=True)
        self.root = ET.Element("div")
        self.stack = [self.root]
        self.feed(html)
        self.close()

    def handle_starttag(self, tag, attrs):
        element = ET.SubElement(self.stack[-1], tag, dict((k, v or "") for k, v in attrs))
        if tag not in self.VOID_TAGS:
            self.stack.append(element)

    def handle_startendtag(self, tag, attrs):
        self.handle_starttag(tag, attrs)
        if tag not in self.VOID_TAGS:
            self.handle_endtag(tag)

    def handle_endtag(self, tag):
        for index in range(len(self.stack) - 1, 0, -1):
            if self.stack[index].tag == tag:
                del self.stack[index:]
                break

    def handle_data(self, data):
        parent = self.stack[-1]
        if len(parent):
            parent[-1].tail = (parent[-1].tail or "") + data
        else:
            parent.text = (parent.text or "") + data


def prepare_pdf_html(html, directory):
    root = ReportHTML(html).root
    # Image tables are too wide for A4. Keep every cell as a labelled event field.
    for parent in list(root.iter()):
        for table in list(parent):
            if table.tag != "table":
                continue
            headers = ["".join(cell.itertext()) for cell in table.findall("./thead/tr/th")]
            if headers == ["时间", "事件", "类型", "说明"]:
                table.set("class", "task-records")
            if table.find(".//img") is None:
                continue
            records = ET.Element("div", {"class": "event-records"})
            records.tail = table.tail
            for row in table.findall("./tbody/tr"):
                record = ET.SubElement(records, "div", {"class": "event-record"})
                for index, cell in enumerate(list(row)):
                    field = ET.SubElement(record, "div", {"class": "event-field"})
                    label = ET.SubElement(field, "strong")
                    label.text = (headers[index] if index < len(headers) else "内容") + "："
                    label.tail = cell.text
                    field.extend(list(cell))
            parent.insert(list(parent).index(table), records)
            parent.remove(table)
    from PIL import Image
    for img in root.iter("img"):
        source = img.get("src", "")
        url = urlsplit(urljoin(directory.as_uri() + "/", source))
        if url.scheme in ("http", "https"):
            img.tag = "a"
            img.text = f"[远程图片：{img.get('alt') or source}]"
            img.attrib.clear()
            img.set("href", url.geturl())
            continue
        if not source or url.scheme != "file" or url.netloc:
            raise RuntimeError(f"不支持的图片路径: {source}")
        image = Path(unquote(url.path))
        if not image.is_file():
            raise RuntimeError(f"图片不存在: {image}")
        try:
            with Image.open(image) as opened:
                opened.verify()
        except (OSError, ValueError) as exc:
            raise RuntimeError(f"图片无法读取: {image}: {exc}") from exc
        img.set("src", image.as_uri())
        for attribute in ("width", "height", "style", "srcset"):
            img.attrib.pop(attribute, None)
    return ET.tostring(root, encoding="unicode", method="html")


def convert_pdf(markdown_path):
    """Render locally, publishing only a complete PDF; never fetch HTTP resources."""
    markdown_path = markdown_path.expanduser().resolve()
    if markdown_path.suffix.lower() != ".md" or not markdown_path.is_file():
        raise RuntimeError(f"请指定存在的 .md 文件: {markdown_path}")
    try:
        import markdown
        from weasyprint import CSS, HTML, default_url_fetcher
    except (ImportError, OSError) as exc:
        raise RuntimeError("PDF 依赖不可用，请按 README 安装 scripts/requirements-pdf.txt "
                           "及 Pango/中文字体。") from exc
    try:
        body = prepare_pdf_html(markdown.markdown(markdown_path.read_text(encoding="utf-8"),
                                                 extensions=["tables", "fenced_code"]),
                                markdown_path.parent)
        resource_errors = []

        def local_fetcher(url, *args, **kwargs):
            if urlsplit(url).scheme != "file" or urlsplit(url).netloc:
                resource_errors.append(f"禁止联网加载资源: {url}")
                raise ValueError(resource_errors[-1])
            try:
                return default_url_fetcher(url, *args, **kwargs)
            except Exception as exc:
                resource_errors.append(f"资源加载失败: {url}: {exc}")
                raise

        pdf_path = markdown_path.with_suffix(".pdf")
        with tempfile.TemporaryDirectory(prefix=".pdf-", dir=markdown_path.parent) as temporary:
            pending = Path(temporary) / "report.pdf"
            HTML(string='<!doctype html><html lang="zh-CN"><meta charset="utf-8">'
                        '<title>巡检报告</title><body>' + body + '</body></html>',
                 base_url=markdown_path.parent.as_uri() + "/", url_fetcher=local_fetcher).write_pdf(
                     pending, stylesheets=[CSS(filename=Path(__file__).with_name("inspection_report.css"))])
            if resource_errors:
                raise RuntimeError("; ".join(resource_errors))
            pending.replace(pdf_path)
    except Exception as exc:
        raise RuntimeError(f"PDF 转换失败: {markdown_path}: {exc}") from exc
    print(f"已生成 PDF: {pdf_path}")
    return pdf_path


def main(argv=None):
    parser = argparse.ArgumentParser(description="拉取端侧巡检报告（Markdown、图片及 JSON）。默认连接 D1M-A。")
    parser.add_argument("--host", default="121.41.75.74", help="SSH 主机或 SSH config 别名")
    parser.add_argument("--user", default="cat", help="SSH 用户（默认 cat）")
    parser.add_argument("--port", type=int, default=20007, help="SSH 端口（默认 20004）")
    parser.add_argument("--remote-dir", default="~/runtime_logs", help="远程报告根目录")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--list", action="store_true", help="列出所有已生成报告，按巡检开始时间倒序，不下载")
    mode.add_argument("--pdf", action="store_true", help="下载后在本地生成 PDF（含已下载的报告）")
    mode.add_argument("--pdf-only", type=Path, metavar="FILE.md", help="只将本地 Markdown 及图片转为 PDF，不连接远端")
    parser.add_argument("--count", type=int, default=1, help="下载份数（默认 1）")
    parser.add_argument("--offset", type=int, default=0, help="跳过最新几份报告（默认 0）")
    parser.add_argument("--output", type=Path,
                        default=Path(__file__).resolve().parents[1] / "downloaded_reports",
                        help="本地根目录，其下按 host_port 保存")
    args = parser.parse_args(argv)
    if not 1 <= args.port <= 65535 or args.count < 1 or args.offset < 0:
        parser.error("port 必须在 1–65535，count 必须大于 0，offset 必须不小于 0。")
    if (not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.-]*", args.user)
            or not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.:-]*", args.host)):
        parser.error("host/user 格式无效。")
    try:
        if args.pdf_only is not None:
            convert_pdf(args.pdf_only)
            return 0
        remote = Remote(args.host, args.user, args.port)
        data = remote.scan(args.remote_dir)
        reports = data["reports"]
        print(f"远端: {remote.target}:{args.port}  {data['root']}\n"
              f"已生成 {len(reports)} 份报告，跳过 {data['skipped']} 个未完整生成的目录。")
        if not reports:
            raise RuntimeError("没有已生成的巡检报告。")
        if args.list:
            print(f"{'OFFSET':<7} {'开始时间（端侧本地时间）':<25} {'状态':<10} 目录")
            for index, report in enumerate(reports):
                print(f"{index:<7} {report['time']:<25} {report['state']:<10} {report['name']}")
            return 0
        selected = select_reports(reports, args.offset, args.count)
        device = re.sub(r"[^A-Za-z0-9_.-]", "_", args.host) + f"_{args.port}"
        output = args.output.expanduser().resolve() / device
        for report in selected:
            print(f"提取: {report['name']} ({report['state']})", flush=True)
            markdown = download_report(remote, data["root"], report, output)
            if args.pdf:
                convert_pdf(markdown)
        return 0
    except (OSError, ValueError, RuntimeError) as exc:
        print(f"错误: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("\n已取消下载。", file=sys.stderr)
        sys.exit(130)
