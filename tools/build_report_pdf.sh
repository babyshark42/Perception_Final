#!/usr/bin/env bash
# Build report/fusion_report.pdf (+ .docx) and report/code_explained.pdf (+ .docx).
# The architecture figure has too much text for A4, so its page in the PDF is replaced
# by an A3 landscape page rendered from docs/architecture/system_architecture.svg.
#   tools/build_report_pdf.sh            (run tools/arch_diagram.py first if the nodes changed)
set -euo pipefail
cd "$(dirname "$0")/../report"
TMP=$(mktemp -d); trap 'rm -rf "$TMP"' EXIT
pdf() { timeout 120 google-chrome --headless --disable-gpu --no-pdf-header-footer --print-to-pdf="$2" "$1" 2>/dev/null; }

# 1) A4 report and the A3 architecture page
pdf fusion_report.html "$TMP/a4.pdf"
CAPTION=$(python3 -c "import re,html;s=open('fusion_report.html').read();m=re.search(r'(รูปที่ 1 System architecture.*?)</p>',s,re.S);print(html.unescape(re.sub(r'<[^>]+>','',m.group(1))).replace(chr(10),' '))")
cat > "$TMP/arch.html" <<EOF
<!DOCTYPE html><html><head><meta charset="utf-8"><style>
@page{size:A3 landscape;margin:0.8cm}body{margin:0;font-family:"TH Sarabun New",Garuda,sans-serif;font-size:15pt;text-align:center}
img{width:100%;max-height:26.2cm;object-fit:contain}</style></head><body>
<img src="file://$PWD/../docs/architecture/system_architecture.svg"><div>$CAPTION</div></body></html>
EOF
pdf "$TMP/arch.html" "$TMP/arch.pdf"

# 2) find the A4 page that holds figure 1 and replace it
N=$(pdfinfo "$TMP/a4.pdf" | awk '/^Pages/{print $2}')
P=""
for i in $(seq 1 "$N"); do
  pdftotext -f "$i" -l "$i" "$TMP/a4.pdf" - | grep -q "รูปที่ 1 System architecture" && { P=$i; break; }
done
[ -n "$P" ] || { echo "figure 1 page not found"; exit 1; }
pdfseparate "$TMP/a4.pdf" "$TMP/p-%03d.pdf"
FILES=()
for i in $(seq 1 "$N"); do
  if [ "$i" = "$P" ]; then FILES+=("$TMP/arch.pdf"); else FILES+=("$(printf "$TMP/p-%03d.pdf" "$i")"); fi
done
pdfunite "${FILES[@]}" fusion_report.pdf
echo "fusion_report.pdf: $N pages, page $P = A3 architecture"

# 3) standalone code explanation + Word versions
pdf code_explained.html code_explained.pdf
pdf cheat_sheet.html cheat_sheet.pdf
for n in fusion_report code_explained; do
  timeout 120 soffice --headless --convert-to "docx:MS Word 2007 XML" "$n.html" >/dev/null 2>&1 || echo "docx $n failed"
done
# 4) copies with the course submission file name
SUBMIT="FRA503(AMR)_Assignment 11_68401"
cp fusion_report.pdf "$SUBMIT.pdf"
cp fusion_report.docx "$SUBMIT.docx"
echo "submission copy: report/$SUBMIT.pdf"
echo "done"
