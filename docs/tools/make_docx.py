#!/usr/bin/env python3
"""docs/R2_방향.docx 를 docs/R2_방향.html 에서 다시 만듭니다.

사용법 (저장소 루트에서):
    python3 docs/tools/make_docx.py
    python3 docs/tools/make_docx.py --html docs/R2_방향.html --out docs/R2_방향.docx

필요: python3, python-docx, Pillow (pip install python-docx pillow).
html을 고친 뒤 이 스크립트를 돌리면 docx가 같은 내용으로 다시 만들어집니다.
맨 위 UML 그림이 있는 부분은 가로(landscape) 페이지, 나머지는 세로 페이지입니다.
문서 속성(작성자 등)은 기존 docs 문서와 같이 비워 둡니다.
"""
import argparse
import copy
import os
import sys
from html.parser import HTMLParser

from docx import Document
from docx.enum.section import WD_ORIENT, WD_SECTION
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Emu, Pt, RGBColor
from PIL import Image

FONT = "Malgun Gothic"
MONO = "Consolas"
HERE = os.path.dirname(os.path.abspath(__file__))
DOCS = os.path.dirname(HERE)


class Node:
    def __init__(self, tag, attrs=None):
        self.tag = tag
        self.attrs = dict(attrs or {})
        self.children = []  # Node or str

    def text(self):
        out = []
        for c in self.children:
            out.append(c if isinstance(c, str) else c.text())
        return "".join(out)

    def find_all(self, tag):
        res = []
        for c in self.children:
            if isinstance(c, Node):
                if c.tag == tag:
                    res.append(c)
                res.extend(c.find_all(tag))
        return res


VOID = {"img", "br", "meta", "link", "hr", "input"}


class TreeBuilder(HTMLParser):
    def __init__(self):
        super().__init__(convert_charrefs=True)
        self.root = Node("root")
        self.stack = [self.root]

    def handle_starttag(self, tag, attrs):
        n = Node(tag, attrs)
        self.stack[-1].children.append(n)
        if tag not in VOID:
            self.stack.append(n)

    def handle_startendtag(self, tag, attrs):
        self.stack[-1].children.append(Node(tag, attrs))

    def handle_endtag(self, tag):
        for i in range(len(self.stack) - 1, 0, -1):
            if self.stack[i].tag == tag:
                del self.stack[i:]
                return

    def handle_data(self, data):
        self.stack[-1].children.append(data)


def set_run_font(run, name=FONT, size=None, bold=None, color=None, italic=None):
    run.font.name = name
    rpr = run._element.get_or_add_rPr()
    rf = rpr.find(qn("w:rFonts"))
    if rf is None:
        rf = OxmlElement("w:rFonts")
        rpr.append(rf)
    for a in ("w:ascii", "w:hAnsi", "w:cs", "w:eastAsia"):
        rf.set(qn(a), name)
    if size is not None:
        run.font.size = Pt(size)
    if bold is not None:
        run.bold = bold
    if italic is not None:
        run.italic = italic
    if color is not None:
        run.font.color.rgb = RGBColor.from_string(color)


def shade(el_pr, fill):
    shd = OxmlElement("w:shd")
    shd.set(qn("w:val"), "clear")
    shd.set(qn("w:color"), "auto")
    shd.set(qn("w:fill"), fill)
    el_pr.append(shd)


def add_inline(par, node, bold=False, code=False, size=10.5, color=None):
    """Add runs for inline content of node."""
    for c in node.children:
        if isinstance(c, str):
            t = c.replace("\n", " ")
            if not t:
                continue
            r = par.add_run(t)
            if code:
                set_run_font(r, MONO, size - 0.5, bold, "0F172A")
            else:
                set_run_font(r, FONT, size, bold, color)
        elif c.tag == "br":
            par.add_run().add_break()
        elif c.tag in ("b", "strong"):
            add_inline(par, c, True, code, size, color)
        elif c.tag == "code":
            add_inline(par, c, bold, True, size, color)
        elif c.tag == "a":
            add_inline(par, c, bold, code, size, "2563EB")
        else:
            add_inline(par, c, bold, code, size, color)


def cell_borders(tc):
    tcpr = tc._tc.get_or_add_tcPr()
    b = OxmlElement("w:tcBorders")
    for side in ("top", "left", "bottom", "right"):
        e = OxmlElement("w:" + side)
        e.set(qn("w:val"), "single")
        e.set(qn("w:sz"), "4")
        e.set(qn("w:color"), "CBD5E1")
        b.append(e)
    tcpr.append(b)
    m = OxmlElement("w:tcMar")
    for side, w in (("top", 60), ("bottom", 60), ("left", 100), ("right", 100)):
        e = OxmlElement("w:" + side)
        e.set(qn("w:type"), "dxa")
        e.set(qn("w:w"), str(w))
        m.append(e)
    tcpr.append(m)


def add_table(doc, tbl_node, width_emu):
    rows = []
    header_rows = 0
    for part in tbl_node.children:
        if isinstance(part, str):
            continue
        if part.tag in ("thead", "tbody"):
            for tr in part.children:
                if isinstance(tr, Node) and tr.tag == "tr":
                    cells = [c for c in tr.children if isinstance(c, Node) and c.tag in ("td", "th")]
                    rows.append((cells, part.tag == "thead"))
        elif part.tag == "tr":
            cells = [c for c in part.children if isinstance(c, Node) and c.tag in ("td", "th")]
            rows.append((cells, False))
    if not rows:
        return
    ncol = max(len(r[0]) for r in rows)
    t = doc.add_table(rows=len(rows), cols=ncol)
    t.autofit = False
    total = int(width_emu / 635)  # EMU -> twips
    # column widths proportional to max text length (min share)
    lens = [1] * ncol
    for cells, _ in rows:
        for j, c in enumerate(cells):
            lens[j] = max(lens[j], min(len(c.text().strip()), 80))
    weights = [max(l, 6) ** 0.7 for l in lens]
    sw = sum(weights)
    widths = [int(total * w / sw) for w in weights]
    grid = t._tbl.find(qn("w:tblGrid"))
    for j, gc in enumerate(grid.findall(qn("w:gridCol"))):
        gc.set(qn("w:w"), str(widths[j]))
    tblpr = t._tbl.tblPr
    tw = tblpr.find(qn("w:tblW"))
    if tw is None:
        tw = OxmlElement("w:tblW")
        tblpr.append(tw)
    tw.set(qn("w:type"), "dxa")
    tw.set(qn("w:w"), str(total))
    for i, (cells, is_head) in enumerate(rows):
        for j in range(ncol):
            cell = t.cell(i, j)
            cell.width = Emu(widths[j] * 635)
            cell_borders(cell)
            p = cell.paragraphs[0]
            p.paragraph_format.space_after = Pt(0)
            if j < len(cells):
                src = cells[j]
                head = is_head or src.tag == "th"
                add_inline(p, src, bold=head, size=9)
                if head:
                    shade(cell._tc.get_or_add_tcPr(), "EEF2F7")
                if "num" in src.attrs.get("class", ""):
                    p.alignment = WD_ALIGN_PARAGRAPH.RIGHT
        if is_head:
            trpr = t.rows[i]._tr.get_or_add_trPr()
            trpr.append(OxmlElement("w:tblHeader"))
    sp = doc.add_paragraph()
    sp.paragraph_format.space_after = Pt(6)


def add_list(doc, lst, level=0, width_emu=None):
    ordered = lst.tag == "ol"
    idx = 0
    for li in lst.children:
        if not isinstance(li, Node) or li.tag != "li":
            continue
        idx += 1
        p = doc.add_paragraph()
        pf = p.paragraph_format
        pf.left_indent = Pt(18 * (level + 1))
        pf.first_line_indent = Pt(-14)
        pf.space_after = Pt(2)
        mark = ("%d. " % idx) if ordered else ("• " if level == 0 else "– ")
        r = p.add_run(mark)
        set_run_font(r, FONT, 10.5)
        inline_holder = Node("span")
        nested = []
        for c in li.children:
            if isinstance(c, Node) and c.tag in ("ul", "ol"):
                nested.append(c)
            elif isinstance(c, Node) and c.tag == "table":
                nested.append(c)
            else:
                inline_holder.children.append(c)
        add_inline(p, inline_holder)
        for n in nested:
            if n.tag == "table":
                add_table(doc, n, width_emu)
            else:
                add_list(doc, n, level + 1, width_emu)


def add_pre(doc, pre):
    text = pre.text()
    for line in text.split("\n"):
        p = doc.add_paragraph()
        pf = p.paragraph_format
        pf.space_after = Pt(0)
        pf.left_indent = Pt(12)
        r = p.add_run(line if line else " ")
        set_run_font(r, MONO, 9)
        shade(p._p.get_or_add_pPr(), "F1F5F9")
    doc.add_paragraph().paragraph_format.space_after = Pt(4)


def content_width(section):
    return section.page_width - section.left_margin - section.right_margin


def content_height(section):
    return section.page_height - section.top_margin - section.bottom_margin


def add_image(doc, src, base, caption, section):
    path = os.path.normpath(os.path.join(base, src))
    with Image.open(path) as im:
        w, h = im.size
    cw = content_width(section)
    ch = content_height(section) - Emu(Pt(30))  # room for the caption line
    scale = min(cw / w, ch / h)
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.page_break_before = True
    p.add_run().add_picture(path, width=Emu(int(w * scale)), height=Emu(int(h * scale)))
    if caption:
        cp = doc.add_paragraph()
        cp.alignment = WD_ALIGN_PARAGRAPH.CENTER
        r = cp.add_run(caption)
        set_run_font(r, FONT, 9, color="5C6370")


def set_landscape(section, landscape):
    w, h = section.page_width, section.page_height
    if landscape and w < h or (not landscape) and w > h:
        section.page_width, section.page_height = h, w
    section.orientation = WD_ORIENT.LANDSCAPE if landscape else WD_ORIENT.PORTRAIT


def blocks_of(container):
    for c in container.children:
        if isinstance(c, Node):
            yield c


def start_portrait(doc, state):
    sec = doc.add_section(WD_SECTION.NEW_PAGE)
    set_landscape(sec, False)
    state["section"] = sec
    state["width"] = content_width(sec)
    state["after_images"] = True


def render_children(doc, node, base, state):
    for c in blocks_of(node):
        render_block(doc, c, base, state)


def render_block(doc, n, base, state):
    tag = n.tag
    if tag in ("header", "div", "nav", "section", "body", "figure"):
        if tag == "div" and n.attrs.get("class", "") in ("sub", "meta"):
            p = doc.add_paragraph()
            p.paragraph_format.space_after = Pt(6)
            if n.attrs.get("class") == "sub":
                add_inline(p, n, bold=True, size=10.5)
            else:
                add_inline(p, n, size=9, color="5C6370")
            return
        if tag == "nav" and "toc" in n.attrs.get("class", ""):
            if state["images_done"] and not state["after_images"]:
                start_portrait(doc, state)
            p = doc.add_paragraph(style="Heading 2")
            add_inline(p, Node("span", []))
            r = p.add_run("목차")
            set_run_font(r, FONT)
            ol = n.find_all("ol")
            if ol:
                for li in ol[0].children:
                    if isinstance(li, Node) and li.tag == "li":
                        tp = doc.add_paragraph()
                        tp.paragraph_format.left_indent = Pt(18)
                        tp.paragraph_format.space_after = Pt(2)
                        add_inline(tp, li)
            return
        if tag == "figure":
            for img in n.find_all("img"):
                caps = n.find_all("figcaption")
                cap = caps[0].text().strip() if caps else ""
                state["break_before_image"] = True  # each UML picture on its own landscape page
                add_image(doc, img.attrs.get("src", ""), base, cap, state["section"])
                state["images_done"] += 1
            return
        render_children(doc, n, base, state)
    elif tag == "h1":
        p = doc.add_paragraph(style="Title")
        add_inline(p, n, size=17)
    elif tag == "h2":
        if state["images_done"] and not state["after_images"]:
            # first h2 after the UML pictures: back to portrait
            start_portrait(doc, state)
        p = doc.add_paragraph(style="Heading 1")
        add_inline(p, n)
    elif tag == "h3":
        p = doc.add_paragraph(style="Heading 2")
        add_inline(p, n)
    elif tag == "h4":
        p = doc.add_paragraph(style="Heading 3")
        add_inline(p, n)
    elif tag == "p":
        p = doc.add_paragraph()
        p.paragraph_format.space_after = Pt(6)
        cls = n.attrs.get("class", "")
        if cls == "sub":
            add_inline(p, n, bold=True, size=10.5)
        elif cls == "meta":
            add_inline(p, n, size=9, color="5C6370")
        else:
            add_inline(p, n)
    elif tag in ("ul", "ol"):
        add_list(doc, n, 0, state["width"])
    elif tag == "table":
        add_table(doc, n, state["width"])
    elif tag == "pre":
        add_pre(doc, n)
    elif tag in ("style", "script"):
        return
    else:
        render_children(doc, n, base, state)


def clear_props(doc):
    cp = doc.core_properties
    cp.author = "Un-named"
    cp.last_modified_by = "Un-named"
    cp.title = ""
    cp.subject = ""
    cp.comments = ""
    cp.keywords = ""
    cp.category = ""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--html", default=os.path.join(DOCS, "R2_방향.html"))
    ap.add_argument("--out", default=os.path.join(DOCS, "R2_방향.docx"))
    a = ap.parse_args()
    tb = TreeBuilder()
    tb.feed(open(a.html, encoding="utf-8").read())
    body = tb.root.find_all("body")[0]
    doc = Document()
    normal = doc.styles["Normal"]
    normal.font.name = FONT
    normal.font.size = Pt(10.5)
    rpr = normal.element.get_or_add_rPr()
    rf = rpr.find(qn("w:rFonts"))
    if rf is None:
        rf = OxmlElement("w:rFonts")
        rpr.append(rf)
    for k in ("w:ascii", "w:hAnsi", "w:cs", "w:eastAsia"):
        rf.set(qn(k), FONT)
    sec = doc.sections[0]
    sec.page_width = Emu(7560310)
    sec.page_height = Emu(10692130)
    for m in ("left_margin", "right_margin", "top_margin", "bottom_margin"):
        setattr(sec, m, Emu(914400))
    set_landscape(sec, True)  # UML pictures at the top
    state = {"section": sec, "width": content_width(sec), "images_done": 0, "after_images": False}
    base = os.path.dirname(os.path.abspath(a.html))
    render_children(doc, body, base, state)
    clear_props(doc)
    doc.save(a.out)
    print("wrote", a.out)


if __name__ == "__main__":
    sys.exit(main())
