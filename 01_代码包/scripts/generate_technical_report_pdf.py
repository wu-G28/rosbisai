#!/usr/bin/env python3
"""Generate the Subject 1 technical report PDF from the Markdown draft."""

from __future__ import annotations

import html
import re
import sys
from pathlib import Path

from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER, TA_LEFT
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import (
    PageBreak,
    Paragraph,
    Preformatted,
    SimpleDocTemplate,
    Spacer,
    Table,
    TableStyle,
)


ROOT = Path(__file__).resolve().parents[1]
SOURCE_MD = ROOT / "submission" / "技术文档" / "技术实施报告_提交前草稿.md"
OUTPUT_PDF = ROOT / "submission" / "技术文档" / "技术实施报告.pdf"


def find_chinese_font() -> Path:
    candidates = [
        Path("C:/Windows/Fonts/simhei.ttf"),
        Path("C:/Windows/Fonts/msyh.ttc"),
        Path("/mnt/c/Windows/Fonts/simhei.ttf"),
        Path("/mnt/c/Windows/Fonts/msyh.ttc"),
        Path("/usr/share/fonts/truetype/wqy/wqy-microhei.ttc"),
        Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"),
    ]
    for candidate in candidates:
        if candidate.exists():
            return candidate
    raise FileNotFoundError("No Chinese-capable font found for PDF generation.")


def register_fonts() -> tuple[str, str]:
    font_path = find_chinese_font()
    font_name = "C15Chinese"
    pdfmetrics.registerFont(TTFont(font_name, str(font_path)))
    return font_name, "Courier"


def clean_inline(text: str) -> str:
    text = html.escape(text.strip())
    text = re.sub(r"`([^`]+)`", r"<font name='Courier'>\1</font>", text)
    text = text.replace(" -&gt; ", " -> ")
    return text


def build_styles(font_name: str, mono_font: str):
    styles = getSampleStyleSheet()
    styles.add(
        ParagraphStyle(
            name="C15Title",
            parent=styles["Title"],
            fontName=font_name,
            fontSize=22,
            leading=30,
            alignment=TA_CENTER,
            spaceAfter=18,
        )
    )
    styles.add(
        ParagraphStyle(
            name="C15H2",
            parent=styles["Heading2"],
            fontName=font_name,
            fontSize=14,
            leading=20,
            textColor=colors.HexColor("#1f2937"),
            spaceBefore=10,
            spaceAfter=6,
            keepWithNext=True,
        )
    )
    styles.add(
        ParagraphStyle(
            name="C15Body",
            parent=styles["BodyText"],
            fontName=font_name,
            fontSize=10.5,
            leading=17,
            firstLineIndent=0,
            alignment=TA_LEFT,
            spaceAfter=5,
        )
    )
    styles.add(
        ParagraphStyle(
            name="C15Bullet",
            parent=styles["BodyText"],
            fontName=font_name,
            fontSize=10.2,
            leading=16,
            leftIndent=14,
            firstLineIndent=-8,
            spaceAfter=3,
        )
    )
    styles.add(
        ParagraphStyle(
            name="C15Code",
            parent=styles["Code"],
            fontName=mono_font,
            fontSize=8.3,
            leading=11,
            textColor=colors.HexColor("#111827"),
            backColor=colors.HexColor("#f3f4f6"),
            borderPadding=6,
            leftIndent=2,
            rightIndent=2,
            spaceBefore=4,
            spaceAfter=8,
        )
    )
    styles.add(
        ParagraphStyle(
            name="C15Table",
            parent=styles["BodyText"],
            fontName=font_name,
            fontSize=8.7,
            leading=12,
        )
    )
    return styles


def table_from_lines(lines: list[str], style: ParagraphStyle) -> Table:
    rows: list[list[Paragraph]] = []
    for line in lines:
        cells = [cell.strip() for cell in line.strip().strip("|").split("|")]
        if all(set(cell) <= {"-", ":"} for cell in cells):
            continue
        rows.append([Paragraph(clean_inline(cell), style) for cell in cells])

    table = Table(rows, colWidths=[43 * mm, 117 * mm], hAlign="LEFT", repeatRows=1)
    table.setStyle(
        TableStyle(
            [
                ("FONTNAME", (0, 0), (-1, -1), style.fontName),
                ("BACKGROUND", (0, 0), (-1, 0), colors.HexColor("#e5e7eb")),
                ("TEXTCOLOR", (0, 0), (-1, 0), colors.HexColor("#111827")),
                ("GRID", (0, 0), (-1, -1), 0.35, colors.HexColor("#9ca3af")),
                ("VALIGN", (0, 0), (-1, -1), "TOP"),
                ("LEFTPADDING", (0, 0), (-1, -1), 5),
                ("RIGHTPADDING", (0, 0), (-1, -1), 5),
                ("TOPPADDING", (0, 0), (-1, -1), 5),
                ("BOTTOMPADDING", (0, 0), (-1, -1), 5),
            ]
        )
    )
    return table


def parse_markdown(markdown: str, styles) -> list:
    story: list = []
    lines = markdown.splitlines()
    index = 0
    first_title = True

    while index < len(lines):
        raw = lines[index]
        line = raw.rstrip()

        if not line:
            story.append(Spacer(1, 3))
            index += 1
            continue

        if line.startswith("```"):
            code_lines: list[str] = []
            index += 1
            while index < len(lines) and not lines[index].startswith("```"):
                code_lines.append(lines[index].rstrip())
                index += 1
            index += 1
            story.append(Preformatted("\n".join(code_lines), styles["C15Code"]))
            continue

        if line.startswith("|"):
            table_lines: list[str] = []
            while index < len(lines) and lines[index].startswith("|"):
                table_lines.append(lines[index])
                index += 1
            story.append(table_from_lines(table_lines, styles["C15Table"]))
            story.append(Spacer(1, 8))
            continue

        if line.startswith("# "):
            if not first_title:
                story.append(PageBreak())
            story.append(Paragraph(clean_inline(line[2:]), styles["C15Title"]))
            first_title = False
            index += 1
            continue

        if line.startswith("## "):
            story.append(Paragraph(clean_inline(line[3:]), styles["C15H2"]))
            index += 1
            continue

        if line.startswith("- "):
            story.append(Paragraph("- " + clean_inline(line[2:]), styles["C15Bullet"]))
            index += 1
            continue

        story.append(Paragraph(clean_inline(line), styles["C15Body"]))
        index += 1

    return story


def add_footer(canvas, doc):
    canvas.saveState()
    canvas.setFont("Helvetica", 8)
    canvas.setFillColor(colors.HexColor("#6b7280"))
    canvas.drawRightString(200 * mm, 10 * mm, f"Page {doc.page}")
    canvas.restoreState()


def main() -> int:
    if not SOURCE_MD.exists():
        print(f"Missing source markdown: {SOURCE_MD}", file=sys.stderr)
        return 1

    OUTPUT_PDF.parent.mkdir(parents=True, exist_ok=True)
    font_name, mono_font = register_fonts()
    styles = build_styles(font_name, mono_font)

    markdown = SOURCE_MD.read_text(encoding="utf-8")
    story = parse_markdown(markdown, styles)

    doc = SimpleDocTemplate(
        str(OUTPUT_PDF),
        pagesize=A4,
        rightMargin=18 * mm,
        leftMargin=18 * mm,
        topMargin=18 * mm,
        bottomMargin=16 * mm,
        title="C15 科目一智能事故勘探与清障技术实施报告",
        author="C15 factory rescue rebuild",
    )
    doc.build(story, onFirstPage=add_footer, onLaterPages=add_footer)
    print(OUTPUT_PDF)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
