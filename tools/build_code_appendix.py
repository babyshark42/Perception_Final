#!/usr/bin/env python3
"""Rebuild 'Appendix A: code explanation' inside report/fusion_report.html from docs/CODE_EXPLAINED.md,
and regenerate report/code_explained.html. Needs the `markdown` package."""
import re
import markdown
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MD = ROOT / 'docs/CODE_EXPLAINED.md'
REPORT = ROOT / 'report/fusion_report.html'
START = '<h2 style="page-break-before:always">ภาคผนวก ก: อธิบายโค้ดแบบละเอียด</h2>'
END = '<h2 style="page-break-before:always">ภาคผนวก ข:'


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


def main():
    md = MD.read_text()
    report = REPORT.read_text()
    css = re.search(r'<style>.*?</style>', report, re.S).group(0)

    # standalone code_explained.html (full document incl. architecture + glossary)
    full = to_html(md.replace('](architecture/', '](../docs/architecture/'))
    full = full.replace('<h2>อภิธานศัพท์</h2>', '<h2 style="page-break-before:always">อภิธานศัพท์</h2>')
    full = full.replace('<img ', '<img style="width:100%" ')
    (ROOT / 'report/code_explained.html').write_text(
        f'<!DOCTYPE html><html lang="th"><head><meta charset="utf-8"><title>อธิบายโค้ด</title>{css}</head><body>{full}</body></html>')

    # appendix: drop title, architecture section and glossary (already in the report)
    a = md[:md.index('## สถาปัตยกรรมระบบ')] + md[md.index('## 1. ภาพรวม'):md.index('## อภิธานศัพท์')]
    a = a.split('\n', 1)[1]
    a = a.replace('ความหมายดูได้ใน [อภิธานศัพท์](#อภิธานศัพท์) ท้ายเอกสาร', 'ความหมายดูได้ในอภิธานศัพท์หน้าสุดท้าย')
    a = a.replace('(รายงานหัวข้อ 4.7)', '(หัวข้อ 4.7)')
    body = to_html(a).replace('<hr />', '')
    body = re.sub(r'<h3>(\d+)\.(\d+) (.*?)</h3>', r'<h4>ก.\1.\2 \3</h4>', body)
    body = re.sub(r'<h2>(\d+)\. (.*?)</h2>', r'<h3>ก.\1 \2</h3>', body)
    i, j = report.index(START), report.index(END)
    REPORT.write_text(report[:i] + START + '\n' + body + '\n' + report[j:])
    print('appendix rebuilt')


if __name__ == '__main__':
    main()
