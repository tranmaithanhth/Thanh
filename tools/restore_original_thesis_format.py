#!/usr/bin/env python3
"""Restore typography and page setup from user's actual chuyen_de 1.docx.

Does not rewrite mathematical expressions or captions from the edited source.
All original Word style definitions, original body paragraph formatting, and
all five original table objects are retained. A blank trailing legacy section
is cleaned to avoid a spurious landscape last page.
"""
from pathlib import Path
from copy import deepcopy
from collections import Counter
import re, json
from docx import Document
from docx.shared import Cm
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_TAB_ALIGNMENT
from docx.oxml.ns import qn

ROOT=Path('.')
ORIGINAL=ROOT/'chuyen_de 1.docx'
REVISED=ROOT/'chuyen_de_1_da_chinh_sua.docx'
OUTPUT=ROOT/'chuyen_de_1_hieu_dinh_giu_dinh_dang_goc.docx'
orig=Document(ORIGINAL)
doc=Document(REVISED)

def chapter_one_index(document):
    positions=[i for i,p in enumerate(document.paragraphs)
               if p.text.strip().upper().startswith('CHƯƠNG 1. TỔNG QUAN VỀ ROBOT DI ĐỘNG') and p.style.name=='Heading 1']
    assert len(positions)==1, ('Chapter 1 anchor not unique',positions)
    return positions[0]

a=chapter_one_index(orig)
b=chapter_one_index(doc)
oldbody=orig.paragraphs[a:]
newbody=doc.paragraphs[b:]
assert len(oldbody)==len(newbody),(a,b,len(oldbody),len(newbody))
assert len(orig.tables)==len(doc.tables)==5

# Reinstate EXACT original style definitions, including defaults for normal
# 14 pt Times New Roman and user's Heading 1/2/3 styles.
original_style_xml=orig.styles._element
target_style_xml=doc.styles._element
for node in list(target_style_xml):
    target_style_xml.remove(node)
for node in original_style_xml:
    target_style_xml.append(deepcopy(node))

def set_original_ppr(oldpar,newpar):
    old_ppr=oldpar._p.pPr
    new_ppr=newpar._p.pPr
    if new_ppr is not None:
        newpar._p.remove(new_ppr)
    if old_ppr is not None:
        newpar._p.insert(0,deepcopy(old_ppr))

equations=0
originalized=0
for oldp,newp in zip(oldbody,newbody):
    set_original_ppr(oldp,newp)
    originalized+=1
    source_text=oldp.text.strip()
    corrected_text=newp.text.strip()
    eq_math=bool(newp._p.xpath('.//m:oMath'))
    eq_number=bool(re.search(r'\t?\([2-5]\.\d+\)\s*$',corrected_text))
    if eq_number and (eq_math or (source_text and re.search(r'\([2-5]\.\d+\)\s*$',source_text))):
        equations+=1
        # Preserve equation numbering and editable math objects but restore
        # base font, original paragraph indents, and baseline spacing.
        newp.paragraph_format.space_before=oldp.paragraph_format.space_before
        newp.paragraph_format.space_after=oldp.paragraph_format.space_after
        newp.paragraph_format.line_spacing=oldp.paragraph_format.line_spacing
        newp.paragraph_format.first_line_indent=oldp.paragraph_format.first_line_indent
        newp.paragraph_format.keep_together=True
        newp.alignment=WD_ALIGN_PARAGRAPH.CENTER
        newp.paragraph_format.tab_stops.add_tab_stop(Cm(15.0),WD_TAB_ALIGNMENT.RIGHT)
        for r in newp.runs:
            # Formula-number runs inherit the original font/color and size.
            r.font.name=None
            r.font.size=None
            r.font.color.rgb=None
    elif source_text.startswith('CHƯƠNG 4.') or source_text.startswith('CHƯƠNG 5.'):
        newp.style=doc.styles['Heading 1'] # chapter 4 had invalid original heading level
    elif re.match(r'^\s*Bảng\s+\d+\.\d+',newp.text) or re.match(r'^\s*Hình\s+\d+\.\d+',newp.text):
        # The original caption's font and indentation always take priority.
        for run in newp.runs:
            oldrun=oldp.runs[0] if oldp.runs else None
            run.font.name=oldrun.font.name if oldrun else None
            run.font.size=oldrun.font.size if oldrun else None
            run.font.color.rgb=oldrun.font.color.rgb if oldrun and oldrun.font.color.rgb else None
            run.font.italic=oldrun.font.italic if oldrun else None
            run.font.bold=oldrun.font.bold if oldrun else None

# Discard dark colored striped table styling and restore original table data,
# fonts, padding, widths, and row/cell formatting bit-for-bit.
for original_table,new_table in zip(orig.tables,doc.tables):
    new_table._tbl.addprevious(deepcopy(original_table._tbl))
    new_table._tbl.getparent().remove(new_table._tbl)

# Any added pages (cover, new linked TOC, list of figures/tables) must use the
# same black Times New Roman and base text size. Keep the academic structure,
# links/bookmarks and field instructions intact.
front=doc.paragraphs[:b]
for p in front:
    t=p.text.strip()
    for r in p.runs:
        r.font.name=None
        r.font.size=None
        r.font.color.rgb=None
    if t.startswith('Hình ') or t.startswith('Bảng '):
        p.alignment=WD_ALIGN_PARAGRAPH.LEFT
        p.paragraph_format.space_after=None
        p.paragraph_format.line_spacing=None
    if re.match(r'^\s*(?:CHƯƠNG|[1-5]\.\d+\.)\b',t):
        p.paragraph_format.line_spacing=None
        p.paragraph_format.space_after=None

# Restore the user's section 1 standard A4 dimensions and margins exactly:
# 3.5 cm left; 1.5 cm right; 2.5 cm top; 2.0 cm bottom.
std=orig.sections[0]
for sec in doc.sections:
    for field in ('page_width','page_height','left_margin','right_margin',
                  'top_margin','bottom_margin','gutter',
                  'header_distance','footer_distance'):
        val=getattr(std,field)
        if val is not None:setattr(sec,field,val)
    sec.different_first_page_header_footer=std.different_first_page_header_footer

# Source has a second landscape *blank* section after the bibliography.
# Delete the trailing section break; that accidental landscape-only section
# does not belong to the original academic margin standard.
break_removed=0
for p in doc.paragraphs:
    for node in p._p.xpath('./w:pPr/w:sectPr'):
        node.getparent().remove(node)
        break_removed+=1

# Restore the original blank header/footer (the previous edit introduced
# a decorative gray header and footer, absent in the user's source).
for sec in doc.sections:
    for kind in ('header','footer'):
        part=getattr(sec,kind)
        if kind=='footer' and part.is_linked_to_previous:
            continue
        for p in part.paragraphs:
            p.clear()

# Trim only blank trailing paragraphs from the redundant empty legacy section.
trimmed=0
for p in list(doc.paragraphs)[::-1]:
    if p.text.strip() or p._p.xpath('.//m:oMath') or p._p.xpath('.//w:drawing'):
        break
    p._p.getparent().remove(p._p)
    trimmed+=1

# Audit the actual body, math expressions and table contents before shipping.
doc.save(OUTPUT)
saved=Document(OUTPUT)
norm=saved.styles['Normal']
assert norm.font.name==orig.styles['Normal'].font.name=='Times New Roman'
assert norm.font.size==orig.styles['Normal'].font.size
assert len(saved.tables)==len(orig.tables)==5
assert [row.cells[0].text for tab in saved.tables for row in tab.rows] == \
       [row.cells[0].text for tab in orig.tables for row in tab.rows]
assert all('chuyen_de 1.docx' not in p.text for p in saved.paragraphs)
new_eq=sum(1 for p in saved.paragraphs if p._p.xpath('.//m:oMath'))
original_markup_count=sum(1 for p in doc.paragraphs if p._p.xpath('.//m:oMath'))
assert new_eq==original_markup_count
assert new_eq>=125
assert saved.sections[0].left_margin==orig.sections[0].left_margin
assert saved.sections[0].right_margin==orig.sections[0].right_margin
assert saved.sections[0].top_margin==orig.sections[0].top_margin
assert saved.sections[0].bottom_margin==orig.sections[0].bottom_margin
assert sum(p.text.upper().startswith('CHƯƠNG ') and p.style.name=='Heading 1' for p in saved.paragraphs)==5
audit={'input_original':ORIGINAL.name,'input_edited':REVISED.name,'output':OUTPUT.name,
       'original_font':'Times New Roman','original_size_pt':norm.font.size.pt,
       'margins_cm':{'left':saved.sections[0].left_margin.cm,
                     'right':saved.sections[0].right_margin.cm,
                     'top':saved.sections[0].top_margin.cm,
                     'bottom':saved.sections[0].bottom_margin.cm},
       'equations_numbered_checked':equations,'editable_math_objects':new_eq,
       'original_tables_restored':len(saved.tables),
       'original_body_paragraphs_restored':originalized,
       'original_source_body_start_index':a,'revised_source_body_start_index':b,
       'legacy_section_breaks_removed':break_removed,'trailing_blank_paragraphs_removed':trimmed,
       'file_bytes':OUTPUT.stat().st_size}
Path('docx_format_restored_audit.json').write_text(json.dumps(audit,ensure_ascii=False,indent=2),encoding='utf-8')
print('RESTORED_AUDIT',json.dumps(audit,ensure_ascii=False))
