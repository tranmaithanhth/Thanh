#!/usr/bin/env python3
"""Build the four-chapter Omni4 thesis as editable Word with OfficeMath equations.

Requirements: pandoc, python-docx. Matches the user's established academic
formatting: Times New Roman 14 pt, left 3.5cm, right 1.5cm, top 2.5cm, bottom 2cm.
Source: report/00..05_*.md. No invented numerical experimental results.
"""
from copy import deepcopy
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
from docx import Document
from docx.shared import Cm, Pt, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.enum.table import WD_TABLE_ALIGNMENT, WD_CELL_VERTICAL_ALIGNMENT
from docx.oxml import OxmlElement
from docx.oxml.ns import qn

ROOT=Path(__file__).resolve().parents[1]
report=ROOT/'report'
parts=sorted(report.glob('[0-9][0-9]_*.md'))
assert len(parts)==6, ('Expected introduction, chapters 1-4, conclusion',parts)
sections=[p.read_text(encoding='utf-8') for p in parts]
# The Word builder inserts a cover. Avoid duplicating the Markdown title on a blank page.
intro=sections[0]
anchor='## MỞ ĐẦU'
if anchor not in intro: raise RuntimeError('Missing introduction section')
sections[0]=intro[intro.index(anchor):]
combined='\n\n'.join(sections)
# Pandoc-to-OfficeMath does not accept TeX \\tag on all runners. Keep
# equation numbers *inside editable Word math* as right-side text labels.
combined=re.sub(r'\\tag\{([0-9]+\.[0-9]+)\}',
                lambda m: '\\qquad\\text{(' + m.group(1) + ')}', combined)
combined=re.sub(r'\\rm\s+([A-Za-z]+)',
                lambda m: '\\mathrm{' + m.group(1) + '}', combined)
output=report/'Thuyet_minh_Omni4_XDrive_DWA_TEB_Nav2.docx'
assert 'CHƯƠNG 1.' in combined and 'CHƯƠNG 4.' in combined
assert 'Chờ dữ liệu' in combined

if not shutil.which('pandoc'):
    raise RuntimeError('pandoc required: sudo apt install pandoc')
with tempfile.TemporaryDirectory() as tmp:
    md=Path(tmp)/'thesis.md'
    intermediate=Path(tmp)/'thesis.docx'
    md.write_text(combined,encoding='utf-8')
    cmd=['pandoc','-f','markdown+tex_math_dollars','-t','docx',
         '--standalone','--wrap=none','-o',str(intermediate),str(md)]
    subprocess.run(cmd,check=True)
    doc=Document(intermediate)

sec=doc.sections[0]
sec.page_width=Cm(21);sec.page_height=Cm(29.7)
sec.left_margin=Cm(3.5);sec.right_margin=Cm(1.5)
sec.top_margin=Cm(2.5);sec.bottom_margin=Cm(2)
sec.header_distance=Cm(1.1);sec.footer_distance=Cm(1.1)

def font(fmt,size,bold=False):
    fmt.name='Times New Roman'
    fmt.size=Pt(size)
    fmt.bold=bold
    fmt.color.rgb=RGBColor(0,0,0)

normal=doc.styles['Normal']
font(normal.font,14)
normal.paragraph_format.first_line_indent=Cm(.75)
normal.paragraph_format.space_after=Pt(4)
normal.paragraph_format.line_spacing=1.25
for level,size,before,after in [('Heading 1',15.5,14,8),
                                ('Heading 2',14,10,5),
                                ('Heading 3',14,8,4)]:
    st=doc.styles[level]
    font(st.font,size,True)
    st.paragraph_format.keep_with_next=True
    st.paragraph_format.first_line_indent=Cm(0)
    st.paragraph_format.space_before=Pt(before)
    st.paragraph_format.space_after=Pt(after)

chapter_count=0
for p in doc.paragraphs:
    txt=p.text.strip()
    if re.match(r'^CHƯƠNG\s+[1-4]\.',txt):
        chapter_count+=1
        p.style=doc.styles['Heading 1']
        p.paragraph_format.page_break_before=True
    elif txt in ['MỞ ĐẦU','KẾT LUẬN VÀ HƯỚNG PHÁT TRIỂN','TÀI LIỆU THAM KHẢO']:
        p.style=doc.styles['Heading 1']
        p.paragraph_format.page_break_before=True
    elif re.match(r'^[1-4]\.\d+\.\s',txt):
        p.style=doc.styles['Heading 2']
    elif re.match(r'^[1-4]\.\d+\.\d+\.\s',txt):
        p.style=doc.styles['Heading 3']
    elif re.match(r'^Vị trí Hình\s+\d+\.\d+',txt):
        p.alignment=WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.first_line_indent=Cm(0)
        for run in p.runs:
            run.font.italic=True
            run.font.size=Pt(11)
    elif p._p.xpath('.//m:oMath') and len(txt)<15:
        p.alignment=WD_ALIGN_PARAGRAPH.CENTER
        p.paragraph_format.first_line_indent=Cm(0)
        p.paragraph_format.keep_together=True
    elif not p.style.name.startswith('Heading'):
        p.alignment=WD_ALIGN_PARAGRAPH.JUSTIFY
assert chapter_count==4,chapter_count

for table in doc.tables:
    table.alignment=WD_TABLE_ALIGNMENT.CENTER
    table.autofit=True
    if 'Table Grid' in doc.styles: table.style='Table Grid'
    for k,row in enumerate(table.rows):
        if k==0:
            header=OxmlElement('w:tblHeader')
            row._tr.get_or_add_trPr().append(header)
        for cell in row.cells:
            cell.vertical_alignment=WD_CELL_VERTICAL_ALIGNMENT.CENTER
            for p in cell.paragraphs:
                p.paragraph_format.first_line_indent=Cm(0)
                p.paragraph_format.line_spacing=1.05
                p.paragraph_format.space_after=Pt(2)
                for run in p.runs:
                    run.font.name='Times New Roman'
                    run.font.size=Pt(10.5)
                    run.font.color.rgb=RGBColor(0,0,0)
                    if k==0: run.font.bold=True

# Add page numbering in footer (plain, black, TNR11).
footer=sec.footer.paragraphs[0]
footer.alignment=WD_ALIGN_PARAGRAPH.RIGHT
footer.paragraph_format.first_line_indent=Cm(0)
r=footer.add_run('Trang ')
r.font.name='Times New Roman';r.font.size=Pt(11)
fld=OxmlElement('w:fldSimple');fld.set(qn('w:instr'),'PAGE')
footer._p.append(fld)

# Create a separate compact cover page before pandoc's Markdown document.
def insert_start(text,pt=14,bold=False,align=WD_ALIGN_PARAGRAPH.CENTER,space=0):
    p=doc.add_paragraph()
    p.text=text
    p.alignment=align
    p.paragraph_format.first_line_indent=Cm(0)
    p.paragraph_format.space_before=Pt(space)
    for r in p.runs:font(r.font,pt,bold)
    doc._body._body.insert(0,p._p)
    return p

# Add in reversed order because insert-at-start reverses chronological order.
cover=[
    ('THUYẾT MINH CHUYÊN ĐỀ',16,True,85),
    ('NGHIÊN CỨU HỆ THỐNG DẪN ĐƯỜNG CHO ROBOT DI ĐỘNG BỐN BÁNH OMNI',17,True,36),
    ('MÔ PHỎNG TRÊN MATLAB VÀ ROS 2 / GAZEBO',15,True,28),
    ('Mô hình: 4 bánh omni X-drive; A* – DWA – TEB rút gọn',13,False,35),
    ('Nội dung: 4 chương về dẫn đường, mô hình toán, điều khiển và mô phỏng',13,False,14),
    ('HÀ NỘI – 2026',13,True,70),
]
for txt,pt,bold,sp in reversed(cover):insert_start(txt,pt,bold,space=sp)
# Insert a page break after cover, before original Markdown content.
from docx.enum.text import WD_BREAK
before=doc.add_paragraph()
before.add_run().add_break(WD_BREAK.PAGE)
doc._body._body.remove(before._p)
doc._body._body.insert(len(cover),before._p)
settings=doc.settings._element
update=settings.find(qn('w:updateFields'))
if update is None:
    update=OxmlElement('w:updateFields');settings.append(update)
update.set(qn('w:val'),'true')
doc.core_properties.title='Hệ thống dẫn đường robot omni bốn bánh'
doc.core_properties.subject='Omni X-drive, DWA, TEB, Nav2, MATLAB, Gazebo'
doc.save(output)

check=Document(output)
math_count=sum(len(p._p.xpath('.//m:oMath')) for p in check.paragraphs)
assert math_count>=25, ('editable math not retained',math_count)
assert len(check.tables)>=4
print('THESIS_BUILT',output,'bytes',output.stat().st_size,
      'paragraphs',len(check.paragraphs),'tables',len(check.tables),
      'editable_math_nodes',math_count)
