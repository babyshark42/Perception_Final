#!/usr/bin/env python3
"""Rebuild 'Appendix A: code explanation' (from docs/CODE_EXPLAINED.md) and 'Appendix C: install + run'
(from README.md) inside report/fusion_report.html,
and regenerate report/code_explained.html. Needs the `markdown` package."""
import html
import re
import markdown
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MD = ROOT / 'docs/CODE_EXPLAINED.md'
REPORT = ROOT / 'report/fusion_report.html'
START = '<h2 style="page-break-before:always">ภาคผนวก ก: อธิบายโค้ดแบบละเอียด</h2>'
END = '<h2 style="page-break-before:always">ภาคผนวก ข:'
START_C = '<h2 style="page-break-before:always">ภาคผนวก ค: ติดตั้งและวิธีรัน</h2>'


def normalize(md):
    """python-markdown needs a blank line before a list and 4-space nesting."""
    out, prev = [], ''
    for line in md.split('\n'):
        is_item = re.match(r'\s*([-*]|\d+\.) ', line)
        if line.startswith('  ') and not line.startswith('    ') and is_item:
            line = '  ' + line                       # 2-space nested item -> 4 spaces
        if is_item and prev.strip() and not re.match(r'\s*([-*]|\d+\.) ', prev) \
                and not prev.startswith('    '):
            out.append('')                           # blank line before a list
        out.append(line)
        prev = line
    return '\n'.join(out)


def to_html(md):
    body = markdown.markdown(normalize(md), extensions=['tables', 'fenced_code'])
    return body.replace('<table>', '<table width="100%" border="1" cellpadding="3">').replace('<td>', '<td class="l">')


def layout(doc):
    """Print layout fixes applied to every generated HTML document.

    - each <pre> gets its own font size: as large as possible (max 9 pt) while its longest
      line still fits the A4 text width (Chrome shrinks the WHOLE page if anything is wider;
      measured: 112 monospace chars fit at 7 pt)
    - the first header row of every table goes into <thead> so Chrome repeats it on each page
    """
    def pre(m):
        text = html.unescape(re.sub(r'<[^>]+>', '', m.group(2)))
        # Thai glyphs come from a proportional fallback font and are wider than a mono cell
        width = lambda line: sum(1.6 if '\u0e00' <= ch <= '\u0e7f' else 1 for ch in line)  # noqa: E731
        longest = max((width(x) for x in text.split('\n')), default=1)
        pt = max(7.0, min(9.0, int(112 * 7 / max(longest, 1) * 2) / 2))
        return f'<pre style="font-size:{pt}pt"{m.group(1)}>{m.group(2)}</pre>'
    doc = re.sub(r'<pre(?: style="font-size:[\d.]+pt")?([^>]*)>(.*?)</pre>', pre, doc, flags=re.S)
    # short identifiers (node / parameter names) must not break mid-word in narrow table columns
    doc = re.sub(r'<code>([^<\s]{1,24})</code>', r'<code style="white-space:nowrap">\1</code>', doc)
    doc = re.sub(r'(<table[^>]*>)\s*(<tr>(?:(?!</tr>).)*?<th.*?</tr>)', r'\1<thead>\2</thead>', doc, flags=re.S)
    return doc


def main():
    md = MD.read_text()
    report = REPORT.read_text()
    css = re.search(r'<style>.*?</style>', report, re.S).group(0)

    # standalone code_explained.html (full document incl. architecture + glossary)
    full = to_html(md.replace('](architecture/', '](../docs/architecture/'))
    full = full.replace('<h2>อภิธานศัพท์</h2>', '<h2 style="page-break-before:always">อภิธานศัพท์</h2>')
    full = full.replace('<img ', '<img style="width:100%" ')
    (ROOT / 'report/code_explained.html').write_text(
        layout(f'<!DOCTYPE html><html lang="th"><head><meta charset="utf-8"><title>อธิบายโค้ด</title>{css}</head><body>{full}</body></html>'))

    # exam cheat sheet (docs/CHEAT_SHEET.md) with the same style
    cs = to_html((ROOT / 'docs/CHEAT_SHEET.md').read_text())
    cs = cs.replace('src="../report/figures/', 'src="figures/').replace('<img ', '<img style="width:100%" ')  # md is in docs/, html in report/
    (ROOT / 'report/cheat_sheet.html').write_text(layout(
        f'<!DOCTYPE html><html lang="th"><head><meta charset="utf-8"><title>Cheat Sheet</title>{css}'
        f'<style>body{{font-size:15pt}}</style></head><body>{cs}</body></html>'))

    # appendix: drop title, architecture section and glossary (already in the report)
    a = md[:md.index('## สถาปัตยกรรมระบบ')] + md[md.index('## 1. ภาพรวม'):md.index('## อภิธานศัพท์')]
    a = a.split('\n', 1)[1]
    a = a.replace('ความหมายดูได้ใน [อภิธานศัพท์](#อภิธานศัพท์) ท้ายเอกสาร', 'ความหมายดูได้ในอภิธานศัพท์หน้าสุดท้าย')
    a = a.replace('(รายงานหัวข้อ 4.7)', '(หัวข้อ 4.7)')
    body = to_html(a).replace('<hr />', '')
    body = re.sub(r'<h3>(\d+)\.(\d+) (.*?)</h3>', r'<h4>ก.\1.\2 \3</h4>', body)
    body = re.sub(r'<h2>(\d+)\. (.*?)</h2>', r'<h3>ก.\1 \2</h3>', body)
    i, j = report.index(START), report.index(END)
    report = report[:i] + START + '\n' + body + '\n' + report[j:]

    # appendix C: install + run, copied from README.md (single source of truth)
    readme = (ROOT / 'README.md').read_text()
    c = readme[readme.index('## ติดตั้ง'):readme.index('## แผนที่ไฟล์')]
    c = re.sub(r'\[([^\]]+)\]\([^)]+\)', r'\1', c)          # links -> plain text
    cbody = to_html(c).replace('<hr />', '')
    n = iter(range(1, 100))
    cbody = re.sub(r'<h2>(.*?)</h2>', lambda m: f'<h3>ค.{next(n)} {m.group(1)}</h3>', cbody)
    cbody = re.sub(r'<h3>(\d+)\. (.*?)</h3>', r'<h4>\1. \2</h4>', cbody)
    gl = '<h2 style="page-break-before:always">อภิธานศัพท์</h2>'
    if START_C in report:
        k = report.index(START_C)
        report = report[:k] + report[report.index(gl):]
    k = report.index(gl)
    report = report[:k] + START_C + '\n' + cbody + '\n' + report[k:]
    REPORT.write_text(layout(report))
    print('appendix A and C rebuilt')


if __name__ == '__main__':
    main()
