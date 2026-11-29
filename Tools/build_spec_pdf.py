#!/usr/bin/env python3
"""Build the firmware spec PDF from its Markdown source.

Converts Docs/KidneyGuardFirmware-ImplementationSpec.md to HTML and prints
it to PDF with headless Google Chrome, next to the Markdown file. ```latex
blocks become MathML, which Chrome renders natively, so the page needs no
scripts or network access. Images are resolved relative to the Markdown
file (Docs/images/...).

Usage:
    python3 Tools/build_spec_pdf.py                  # the firmware spec
    python3 Tools/build_spec_pdf.py Docs/Other.md -o out.pdf
    python3 Tools/build_spec_pdf.py --html spec.html # keep the HTML too

Requires markdown and latex2mathml (see Tools/requirements.txt) and Google
Chrome. Set CHROME to the browser binary if it isn't found.
"""
import argparse
import html
import os
import pathlib
import re
import shutil
import subprocess
import sys
import tempfile

import latex2mathml.converter
import markdown

REPO = pathlib.Path(__file__).resolve().parent.parent
DEFAULT_SOURCE = REPO / "Docs" / "KidneyGuardFirmware-ImplementationSpec.md"
CHROME_CANDIDATES = [
    "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
    "/Applications/Chromium.app/Contents/MacOS/Chromium",
    "google-chrome",
    "chromium",
    "chromium-browser",
]

SANS = "'Helvetica Neue', Helvetica, Arial, sans-serif"
CSS = f"""
@page {{ size: Letter; margin: 0.9in 1in; }}
body {{ font-family: Georgia, 'Times New Roman', serif; font-size: 11pt;
       line-height: 1.5; color: #1a1a1a; }}
h1, h2, h3, h4 {{ font-family: {SANS}; font-weight: 700; break-after: avoid; }}
h1 {{ font-size: 24pt; line-height: 1.25; margin: 0 0 0.4em; }}
h2 {{ font-size: 15pt; margin: 1.6em 0 0.5em; }}
h3 {{ font-size: 12.5pt; margin: 1.3em 0 0.4em; }}
p, li {{ orphans: 3; widows: 3; }}
.label {{ font-family: {SANS}; font-weight: 700; margin: 1.2em 0 0.4em;
         break-after: avoid; }}
table {{ border-collapse: collapse; width: 100%; margin: 0.9em 0;
        font-family: {SANS}; font-size: 9pt; line-height: 1.4; }}
tr {{ break-inside: avoid; }}
th, td {{ border-bottom: 1px solid #d4d4d4; padding: 5px 8px 5px 0;
         text-align: left; vertical-align: top; }}
th {{ font-weight: 700; border-bottom: 1.5px solid #9a9a9a; }}
code {{ font-family: Menlo, Consolas, monospace; font-size: 0.86em;
       background: #f3f3f3; padding: 0 3px; border-radius: 3px; }}
pre {{ background: #f6f6f6; padding: 8px 10px; border-radius: 4px;
      white-space: pre-wrap; break-inside: avoid; }}
pre code {{ background: none; padding: 0; }}
.math {{ margin: 0.9em 0; break-inside: avoid; }}
math {{ font-size: 1.15em; }}
img {{ display: block; max-width: 100%; max-height: 8.4in; margin: 0.8em auto;
      break-inside: avoid; }}
"""


def markdown_to_html(source):
    text = source.read_text()
    body = markdown.markdown(text, extensions=["tables", "fenced_code", "sane_lists"])

    def to_math(m):
        tex = html.unescape(m.group(1)).strip()
        return ('<div class="math">'
                + latex2mathml.converter.convert(tex, display="block") + "</div>")

    body = re.sub(r'<pre><code class="language-latex">(.*?)</code></pre>',
                  to_math, body, flags=re.S)
    # A paragraph that is only bold text is a subheading
    body = re.sub(r"<p><strong>([^<]*)</strong></p>", r'<p class="label">\1</p>', body)
    title = html.escape(text.splitlines()[0].lstrip("# ").strip())
    base = source.parent.resolve().as_uri() + "/"
    return (f'<!doctype html><html><head><meta charset="utf-8"><base href="{base}">'
            f"<title>{title}</title><style>{CSS}</style></head>"
            f"<body>{body}</body></html>")


def find_chrome():
    for candidate in [os.environ.get("CHROME")] + CHROME_CANDIDATES:
        if candidate and (os.path.isfile(candidate) or shutil.which(candidate)):
            return candidate
    sys.exit("Google Chrome not found, set CHROME to the browser binary")


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("source", nargs="?", type=pathlib.Path, default=DEFAULT_SOURCE,
                        help="Markdown file (default: the firmware spec)")
    parser.add_argument("-o", "--output", type=pathlib.Path,
                        help="PDF file (default: next to the source, .pdf)")
    parser.add_argument("--html", type=pathlib.Path,
                        help="also save the intermediate HTML here")
    args = parser.parse_args()

    source = args.source.resolve()
    output = (args.output or source.with_suffix(".pdf")).resolve()
    page = markdown_to_html(source)
    if args.html:
        args.html.write_text(page)

    # Print to a temporary file and only then replace the output, so a failed
    #  run leaves the existing PDF alone and can't pass for a successful one
    with tempfile.TemporaryDirectory() as tmp:
        html_path = pathlib.Path(tmp) / "spec.html"
        pdf_path = pathlib.Path(tmp) / "spec.pdf"
        html_path.write_text(page)
        result = subprocess.run(
            [find_chrome(), "--headless", "--disable-gpu", "--no-pdf-header-footer",
             f"--print-to-pdf={pdf_path}", html_path.as_uri()],
            capture_output=True, text=True)
        if result.returncode != 0 or not pdf_path.exists():
            sys.exit(f"Chrome failed to print the PDF:\n{result.stderr}")
        shutil.move(pdf_path, output)
    print(f"wrote {output}")


if __name__ == "__main__":
    main()
