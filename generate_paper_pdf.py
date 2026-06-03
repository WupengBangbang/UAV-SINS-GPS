#!/usr/bin/env python3
"""
Generate PDF paper from Markdown source using pandoc -> HTML -> Edge PDF.
Handles CJK text, LaTeX math (via MathML), and embedded figures.
"""

import os
import sys
import subprocess
import shutil

# === Paths (auto-detect: use the directory where this script lives) ===
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
SOURCE_MD  = os.path.join(SCRIPT_DIR, "VBAKF_NG_DCS_论文.md")
OUTPUT_HTML = os.path.join(SCRIPT_DIR, "VBAKF_NG_DCS_论文.html")
OUTPUT_PDF  = os.path.join(SCRIPT_DIR, "VBAKF_NG_DCS_论文.pdf")
PAPER_FIGS  = os.path.join(SCRIPT_DIR, "paper_figures")

# Auto-detect Edge browser
EDGE_CANDIDATES = [
    r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
    r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
]
EDGE = None
for p in EDGE_CANDIDATES:
    if os.path.isfile(p):
        EDGE = p
        break
if EDGE is None:
    print("[ERROR] Microsoft Edge not found. Please install Edge or update EDGE path in this script.")
    sys.exit(1)

# === Step 1: Check figures ===
if os.path.isdir(PAPER_FIGS) and len(os.listdir(PAPER_FIGS)) > 0:
    print(f"[OK] Found figures in {PAPER_FIGS} ({len(os.listdir(PAPER_FIGS))} files)")
else:
    os.makedirs(PAPER_FIGS, exist_ok=True)
    print(f"[WARN] paper_figures is empty or missing at {PAPER_FIGS}")
    print("       Run MATLAB scripts first to generate figures. PDF will use placeholders.")
local_figs = PAPER_FIGS

# === Step 2: Custom CSS for Chinese academic paper ===
CSS = r"""
<style>
@page {
    size: A4;
    margin: 2.5cm 2.5cm 2.5cm 2.5cm;
}
body {
    font-family: "SimSun", "宋体", "Microsoft YaHei", serif;
    font-size: 10.5pt;
    line-height: 1.8;
    color: #000;
    max-width: none;
    text-align: justify;
}
h1 {
    font-family: "SimHei", "黑体", "Microsoft YaHei", sans-serif;
    font-size: 18pt;
    text-align: center;
    margin-top: 0.5cm;
    margin-bottom: 0.3cm;
    font-weight: bold;
    page-break-before: avoid;
}
h1 + p {
    text-align: center;
    font-family: "Times New Roman", "SimSun", serif;
    font-size: 12pt;
    font-style: italic;
}
h2 {
    font-family: "SimHei", "黑体", "Microsoft YaHei", sans-serif;
    font-size: 14pt;
    margin-top: 0.6cm;
    margin-bottom: 0.3cm;
    font-weight: bold;
}
h3 {
    font-family: "SimHei", "黑体", "Microsoft YaHei", sans-serif;
    font-size: 12pt;
    margin-top: 0.4cm;
    margin-bottom: 0.2cm;
    font-weight: bold;
}
h4 {
    font-family: "SimHei", "黑体", "Microsoft YaHei", sans-serif;
    font-size: 10.5pt;
    margin-top: 0.3cm;
    margin-bottom: 0.2cm;
    font-weight: bold;
}
p {
    text-indent: 2em;
    margin: 0.15cm 0;
}
/* No indent for paragraphs right after headings that are centered */
h1 + p, hr + p {
    text-indent: 0;
}
/* Abstract styling */
strong:first-child {
    font-family: "SimHei", "黑体", sans-serif;
}
table {
    width: 100%;
    border-collapse: collapse;
    margin: 0.4cm auto;
    font-size: 9pt;
    page-break-inside: avoid;
}
th, td {
    border-top: 1px solid #000;
    border-bottom: 1px solid #000;
    padding: 4px 8px;
    text-align: center;
}
th {
    font-weight: bold;
    border-bottom: 1px solid #000;
}
thead tr:first-child th {
    border-top: 2px solid #000;
}
tbody tr:last-child td {
    border-bottom: 2px solid #000;
}
td:first-child, th:first-child {
    text-align: left;
}
/* Figure styling */
img {
    max-width: 100%;
    display: block;
    margin: 0.3cm auto;
}
figure {
    text-align: center;
    margin: 0.5cm auto;
    page-break-inside: avoid;
}
figcaption {
    font-size: 9pt;
    text-align: center;
    margin-top: 0.2cm;
}
/* Math */
math {
    font-size: 10.5pt;
}
.math-tag {
    float: right;
}
/* Reference list */
h2 + p[id^="ref"], .references p {
    text-indent: 0;
    padding-left: 2em;
    text-indent: -2em;
}
/* Horizontal rules */
hr {
    border: none;
    border-top: 0.5px solid #999;
    margin: 0.4cm 0;
}
/* Bold text in tables */
td strong, th strong {
    font-weight: bold;
}
/* Algorithm box */
.algorithm-box {
    border: 1px solid #000;
    padding: 0.3cm;
    margin: 0.5cm 0;
    page-break-inside: avoid;
}
/* List items for contributions */
ol, ul {
    margin: 0.2cm 0;
    padding-left: 2em;
}
li {
    margin: 0.1cm 0;
}
/* Print settings */
@media print {
    body { margin: 0; }
    h2 { page-break-before: auto; }
}
/* Fix image alt text as caption */
img + br + em, p:has(> img) + p > strong {
    font-size: 9pt;
    text-align: center;
    display: block;
}
/* Figure caption bold text */
p > strong:only-child {
    display: block;
    text-align: center;
    font-size: 9pt;
    text-indent: 0;
}
</style>
"""

# === Step 3: Convert MD to HTML via pandoc ===
print("[INFO] Converting Markdown to HTML via pandoc...")

# Build pandoc command
pandoc_cmd = [
    "pandoc",
    SOURCE_MD,
    "-o", OUTPUT_HTML,
    "--standalone",
    "--mathml",
    "--metadata", "title= ",
    "--wrap=none",
]

result = subprocess.run(pandoc_cmd, capture_output=True, text=True)
if result.returncode != 0:
    print(f"[ERROR] pandoc failed: {result.stderr}")
    sys.exit(1)
print("[OK] pandoc conversion complete")

# === Step 4: Inject custom CSS into HTML ===
print("[INFO] Injecting CSS styling...")
with open(OUTPUT_HTML, "r", encoding="utf-8") as f:
    html = f.read()

# Fix image paths to use absolute paths
html = html.replace('src="paper_figures/', f'src="file:///{local_figs.replace(os.sep, "/")}/'.replace("file:////", "file:///"))

# Handle missing images - replace img tags with placeholders if files don't exist
import re
def fix_img(match):
    full_tag = match.group(0)
    src_match = re.search(r'src="([^"]*)"', full_tag)
    if src_match:
        src = src_match.group(1)
        # Convert file:/// URL to local path
        local_path = src.replace("file:///", "").replace("/", os.sep)
        if not os.path.exists(local_path):
            alt_match = re.search(r'alt="([^"]*)"', full_tag)
            alt_text = alt_match.group(1) if alt_match else "图片"
            return f'<div style="border:2px dashed #999; padding:40px; text-align:center; margin:10px auto; color:#666; font-size:11pt; background:#f9f9f9;">[{alt_text}]<br><span style="font-size:9pt;">请先运行MATLAB仿真脚本生成图片后重新生成PDF</span></div>'
    return full_tag

html = re.sub(r'<img[^>]*>', fix_img, html)

# Inject CSS
html = html.replace("</head>", CSS + "\n</head>")

# Add proper lang attribute for CJK
html = html.replace("<html", '<html lang="zh-CN"', 1)

with open(OUTPUT_HTML, "w", encoding="utf-8") as f:
    f.write(html)
print("[OK] CSS injection complete")

# === Step 5: Convert HTML to PDF via Edge headless ===
print("[INFO] Converting HTML to PDF via Edge headless...")

edge_cmd = [
    EDGE,
    "--headless",
    "--disable-gpu",
    "--no-sandbox",
    "--print-to-pdf=" + OUTPUT_PDF,
    "--print-to-pdf-no-header",
    "--no-pdf-header-footer",
    "file:///" + OUTPUT_HTML.replace("\\", "/"),
]

result = subprocess.run(edge_cmd, capture_output=True, text=True, timeout=60)

if os.path.exists(OUTPUT_PDF) and os.path.getsize(OUTPUT_PDF) > 1000:
    file_size_kb = os.path.getsize(OUTPUT_PDF) / 1024
    print(f"[OK] PDF generated: {OUTPUT_PDF} ({file_size_kb:.0f} KB)")
else:
    print(f"[WARN] PDF may not have generated correctly")
    if result.stderr:
        print(f"  stderr: {result.stderr[:500]}")

print("\nDone!")
print(f"  Markdown: {SOURCE_MD}")
print(f"  HTML:     {OUTPUT_HTML}")
print(f"  PDF:      {OUTPUT_PDF}")
