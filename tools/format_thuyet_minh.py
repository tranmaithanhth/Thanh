#!/usr/bin/env python3
"""Restyle Ackermann research thesis without changing the original Word upload.

Source: chuyen_de 1.docx. Output: chuyen_de_1_da_chinh_sua.docx.
Keeps scientific prose; fixes unrelated copy/paste preface, Word heading levels,
numbered equations, real table captions, and caption indices with page refs.
"""
import re
import copy
import io
import json
import shutil
import subprocess
import tempfile
from collections import defaultdict
from pathlib import Path
from docx import Document
from docx.enum.style import WD_STYLE_TYPE
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_BREAK, WD_TAB_ALIGNMENT
from docx.enum.table import WD_TABLE_ALIGNMENT, WD_CELL_VERTICAL_ALIGNMENT
from docx.shared import Cm, Pt, RGBColor
from docx.oxml import OxmlElement
from docx.oxml.ns import qn

SOURCE=Path('chuyen_de 1.docx')
OUTPUT=Path('chuyen_de_1_da_chinh_sua.docx')
doc=Document(SOURCE)
ORIGINAL=len(doc.paragraphs)
navy=RGBColor(29,57,87)
gray=RGBColor(92,107,120)
font_name='Times New Roman'
def set_font(font, size, bold=None, color=None):
    font.name=font_name
    font.size=Pt(size)
    if bold is not None:font.bold=bold
    if color is not None:font.color.rgb=color

normal=doc.styles['Normal']
set_font(normal.font,11.75)
normal.paragraph_format.space_after=Pt(3)
normal.paragraph_format.line_spacing=1.13
normal.paragraph_format.first_line_indent=Cm(.60)
for nm,size,bold,before,after in [('Heading 1',14.5,True,11,5),
                                  ('Heading 2',12.5,True,8,3),
                                  ('Heading 3',11.8,True,6,2)]:
    st=doc.styles[nm]
    set_font(st.font,size,bold,navy)
    st.paragraph_format.space_before=Pt(before)
    st.paragraph_format.space_after=Pt(after)
    st.paragraph_format.first_line_indent=Cm(0)
    st.paragraph_format.keep_with_next=True
    st.paragraph_format.keep_together=True
for name in ('Caption Table','Caption Figure'):
    st=doc.styles[name] if name in doc.styles else doc.styles.add_style(name, WD_STYLE_TYPE.PARAGRAPH)
    set_font(st.font,10.8,False,gray)
    st.paragraph_format.first_line_indent=Cm(0)
    st.paragraph_format.space_before=Pt(4)
    st.paragraph_format.space_after=Pt(5)
    st.paragraph_format.keep_with_next=name=='Caption Table'

# Source front matter was copied from an unrelated robot-arm project (92 paragraphs).
assert 'CHƯƠNG 1. TỔNG QUAN' in doc.paragraphs[92].text, 'Unexpected original layout; stop safely'
for _ in range(92):
    el=doc.paragraphs[0]._element
    el.getparent().remove(el)

# Heading hierarchy and substantive text, not blind document replacement.
for p in doc.paragraphs:
    text=p.text.strip()
    if re.match(r'^CHƯƠNG\s+[1-5]\.',text,re.I):
        p.style=doc.styles['Heading 1']
        p.paragraph_format.page_break_before=not text.startswith('CHƯƠNG 1.')
    elif text.lower()=='tài liệu tham khảo':
        p.style=doc.styles['Heading 1']
        p.paragraph_format.page_break_before=True
        p.text='TÀI LIỆU THAM KHẢO'
    elif re.match(r'^Kết luận chương \d+',text,re.I):
        p.style=doc.styles['Heading 2']
    elif re.match(r'^\d+\.\d+\.\s',text):
        p.style=doc.styles['Heading 2']
    elif re.match(r'^\d+\.\d+\.\d+\.\s',text):
        p.style=doc.styles['Heading 3']
    if p.style.name=='Normal' and not text.startswith('[') and not text.startswith('Bảng '):
        p.alignment=WD_ALIGN_PARAGRAPH.JUSTIFY

# Enable update of Word fields on opening.
settings=doc.settings._element
upd=settings.find(qn('w:updateFields'))
if upd is None:
    upd=OxmlElement('w:updateFields')
    settings.append(upd)
upd.set(qn('w:val'),'true')

# Chapter-numbered equations (source equations are largely Unicode plain text).
eq_sequence=defaultdict(int)
eq_report=[]
math_re=re.compile(r'\((?P<ch>[2-5])\.(?P<ix>\d{1,3})\)\s*$')
tag_re=re.compile(r'\\tag\{(?P<ch>[2-5])\.(?P<ix>\d+)\}')
def add_field(run,instruction,placeholder=''):
    begin=OxmlElement('w:fldChar');begin.set(qn('w:fldCharType'),'begin')
    instr=OxmlElement('w:instrText');instr.set(qn('xml:space'),'preserve');instr.text=' '+instruction+' '
    separate=OxmlElement('w:fldChar');separate.set(qn('w:fldCharType'),'separate')
    txt=OxmlElement('w:t');txt.text=placeholder
    end=OxmlElement('w:fldChar');end.set(qn('w:fldCharType'),'end')
    for e in (begin,instr,separate,txt,end):run._r.append(e)

def latex_math_node(expression):
    if not shutil.which('pandoc'):
        return None
    try:
        with tempfile.TemporaryDirectory() as td:
            file=Path(td)/'expr.docx'
            txt='$$\n'+expression+'\n$$\n'
            p=subprocess.run(['pandoc','-f','markdown','-t','docx','-o',str(file)],
                             input=txt,text=True,capture_output=True,timeout=15)
            if p.returncode: return None
            generated=Document(file)
            for pa in generated.paragraphs:
                eq=pa._p.xpath('.//m:oMath')
                if eq:return copy.deepcopy(eq[0])
                eq=pa._p.xpath('.//m:oMathPara')
                if eq:return copy.deepcopy(eq[0])
    except Exception:return None
    return None

# Locate chapter by heading rather than trusting broken old TOC numbers.
chapter=0
for p in list(doc.paragraphs):
    s=p.text.strip()
    h=re.match(r'^CHƯƠNG\s+([1-5])\.',s,re.I)
    if h:
        chapter=int(h.group(1))
        continue
    if chapter<2 or chapter>5:continue
    m=tag_re.search(s) or math_re.search(s)
    if not m:continue
    # Avoid treating a narrative reference at the END of a paragraph as a formula.
    if not ('=' in s or '\\' in s or '≤' in s or '>' in s or 'arg min' in s or '∈' in s):
        continue
    eq_sequence[chapter]+=1
    new_num=f'{chapter}.{eq_sequence[chapter]}'
    old_num=f"{m.group('ch')}.{m.group('ix')}"
    raw=s
    if tag_re.search(s):
        latex=re.sub(r'\\tag\{[2-5]\.\d+\}','',s)
        latex=latex.strip()
        latex=re.sub(r'^\[|\]$','',latex).strip()
        latex=latex.replace('\\\n','\\\\\n')
        p.clear()
        node=latex_math_node(latex)
        if node is not None:p._p.append(node)
        else:p.add_run(latex.replace('\\mathbf','').replace('\\mathrm',''))
    else:
        expr=math_re.sub('',s).strip().rstrip('.')
        if old_num=='3.20':expr='u* = arg min J_DWA(u), u thuộc tập ứng viên an toàn'
        if old_num=='2.44':expr='Fzi = max(0, ktΔi + ctΔ̇i) nếu Δi > 0; Fzi = 0 nếu Δi ≤ 0'
        if old_num=='3.33':expr='B* = arg min J_TEB(B)'
        # Preserve original Unicode mathematical symbols; no invented equivalence.
        p.text=expr
    p.add_run('\t('+new_num+')')
    p.style=doc.styles['Normal']
    p.alignment=WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.first_line_indent=Cm(0)
    p.paragraph_format.space_before=Pt(5)
    p.paragraph_format.space_after=Pt(6)
    p.paragraph_format.keep_together=True
    # Tab on the right for the equation number.
    p.paragraph_format.tab_stops.add_tab_stop(Cm(15.1), WD_TAB_ALIGNMENT.RIGHT)
    eq_report.append({'old':old_num,'new':new_num,'latex':bool(tag_re.search(raw))})

# Group aligned multi-line formulas into one numbered display, so equation
# numbers apply to the complete system rather than only its final line.
merge_lines={'2.20':3,'2.62':4,'3.8':1,'3.9':1,'3.13':3}
from docx.text.paragraph import Paragraph as DocxParagraph
for p in list(doc.paragraphs):
    number=re.search(r'\((\d+\.\d+)\)\s*
bookmark_id=200
captions={'table':[],'figure':[]}
def bookmark(paragraph,name):
    global bookmark_id
    bookmark_id+=1
    start=OxmlElement('w:bookmarkStart')
    start.set(qn('w:id'),str(bookmark_id))
    start.set(qn('w:name'),name)
    end=OxmlElement('w:bookmarkEnd')
    end.set(qn('w:id'),str(bookmark_id))
    paragraph._p.insert(0,start)
    paragraph._p.append(end)
    return name

figure_pat=re.compile(r'\[(?:Chèn Hình|Vị trí chèn Hình)\s+(\d+)\.(\d+)\s*:\s*(.*?)\]\s*',re.I|re.S)
table_pat=re.compile(r'^\s*Bảng\s+([1-5])\.(\d+)\.\s*(.*?)\s*$',re.I|re.S)
figcount=defaultdict(int)
tabcount=defaultdict(int)
chapter=0
for p in list(doc.paragraphs):
    t=p.text.strip()
    h=re.match(r'^CHƯƠNG\s+([1-5])\.',t,re.I)
    if h:chapter=int(h.group(1))
    mm=table_pat.match(t)
    if mm and chapter:
        tabcount[chapter]+=1
        number=f'{chapter}.{tabcount[chapter]}'
        title=mm.group(3).strip()
        p.text=f'Bảng {number}. {title}'
        p.style=doc.styles['Caption Table']
        p.alignment=WD_ALIGN_PARAGRAPH.CENTER
        key=bookmark(p,'tbl_'+number.replace('.','_'))
        captions['table'].append((number,title,key))
    else:
        mf=figure_pat.search(t)
        if mf and chapter:
            figcount[chapter]+=1
            number=f'{chapter}.{figcount[chapter]}'
            title=mf.group(3).strip().rstrip('.')
            title=re.sub(r'(?<![A-Za-z])A(?=\s|[–—-])', 'A*', title) if ('tuyến A' in title or 'thuật toán A' in title or 'hệ thống A' in title) else title
            p.text=f'Hình {number}. {title} [Vị trí bổ sung hình minh họa]'
            p.style=doc.styles['Caption Figure']
            p.alignment=WD_ALIGN_PARAGRAPH.CENTER
            for run in p.runs:
                run.font.italic=True
            key=bookmark(p,'fig_'+number.replace('.','_'))
            captions['figure'].append((number,title,key))

# Format actual tables in place, never rebuild/copy data.
from docx.enum.table import WD_ROW_HEIGHT_RULE
for tab in doc.tables:
    tab.alignment=WD_TABLE_ALIGNMENT.CENTER
    tab.autofit=True
    for i,row in enumerate(tab.rows):
        if i==0:
            trPr=row._tr.get_or_add_trPr()
            repeat=OxmlElement('w:tblHeader');repeat.set(qn('w:val'),'true');trPr.append(repeat)
        for cell in row.cells:
            cell.vertical_alignment=WD_CELL_VERTICAL_ALIGNMENT.CENTER
            if i==0 or (i%2==0):
                tcPr=cell._tc.get_or_add_tcPr()
                sh=OxmlElement('w:shd')
                sh.set(qn('w:fill'),'23486B' if i==0 else 'EDF2F6')
                tcPr.append(sh)
            for par in cell.paragraphs:
                par.paragraph_format.space_after=Pt(2)
                par.paragraph_format.first_line_indent=Cm(0)
                for run in par.runs:
                    run.font.name=font_name
                    run.font.size=Pt(10.5)
                    if i==0:
                        run.font.bold=True
                        run.font.color.rgb=RGBColor(255,255,255)

# Header/footer and A4 format.
for sec in doc.sections:
    sec.page_width=Cm(21)
    sec.page_height=Cm(29.7)
    sec.top_margin=Cm(1.9)
    sec.bottom_margin=Cm(1.9)
    sec.left_margin=Cm(3)
    sec.right_margin=Cm(2)
    sec.header_distance=Cm(1.1)
    sec.footer_distance=Cm(1.0)
    head=sec.header.paragraphs[0] if sec.header.paragraphs else sec.header.add_paragraph()
    head.text='THUYẾT MINH ROBOT DI ĐỘNG (1,1)  |  MATLAB – ROS 2/GAZEBO'
    head.alignment=WD_ALIGN_PARAGRAPH.RIGHT
    for run in head.runs:set_font(run.font,8.5,False,gray)
    foot=sec.footer.paragraphs[0] if sec.footer.paragraphs else sec.footer.add_paragraph()
    foot.text='CHUYÊN ĐỀ ĐỘNG LỰC HỌC VÀ DẪN ĐƯỜNG'
    foot.alignment=WD_ALIGN_PARAGRAPH.RIGHT
    r=foot.add_run('  •  Trang ')
    r.font.size=Pt(8.5)
    add_field(foot.add_run(),'PAGE','1')
    for run in foot.runs:
        run.font.name=font_name;run.font.size=Pt(8.5);run.font.color.rgb=gray

# Insert rebuilt academic front matter before the original Chapter 1.
anchor=doc.paragraphs[0]._p
def insert(text='',style=None):
    p=doc.add_paragraph(style=style)
    p.text=text
    anchor.addprevious(p._p)
    return p
def title(text,first=False):
    p=insert(text,'Heading 1')
    p.paragraph_format.page_break_before=not first
    return p
def page_break():
    p=insert()
    p.add_run().add_break(WD_BREAK.PAGE)
    return p

p=insert('THUYẾT MINH CHUYÊN ĐỀ')
p.alignment=WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_before=Pt(90)
for r in p.runs:set_font(r.font,17,True,navy)
p=insert('NGHIÊN CỨU MÔ HÌNH ĐỘNG LỰC HỌC VÀ HỆ THỐNG DẪN ĐƯỜNG CHO ROBOT DI ĐỘNG (1,1)')
p.alignment=WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_before=Pt(32)
for r in p.runs:set_font(r.font,18,True,navy)
p=insert('MÔ PHỎNG TRÊN MATLAB VÀ ROS 2 / GAZEBO')
p.alignment=WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_before=Pt(20)
for r in p.runs:set_font(r.font,15,True)
p=insert('Đối tượng: Robot Ackermann bốn bánh, hai bánh sau dẫn động, hai bánh trước đánh lái.')
p.alignment=WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_before=Pt(36)
p=insert('Hà Nội, 2026')
p.alignment=WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_before=Pt(100)
page_break()
p=title('MỤC LỤC',True)
p=insert()
p.paragraph_format.first_line_indent=Cm(0)
add_field(p.add_run(),'TOC \\o "1-2" \\h \\z \\u','Cập nhật mục lục: Ctrl+A, F9 trong Microsoft Word.')
page_break()
title('DANH MỤC CÁC BẢNG',True)
for n,t,k in captions['table']:
    p=insert(f'Bảng {n}. {t}')
    p.paragraph_format.first_line_indent=Cm(0)
    p.paragraph_format.tab_stops.add_tab_stop(Cm(15.1),WD_TAB_ALIGNMENT.RIGHT)
    p.add_run('\t')
    add_field(p.add_run(),f'PAGEREF {k} \\h','')
page_break()
title('DANH MỤC CÁC HÌNH VẼ',True)
p=insert('Các hình dưới đây là vị trí dự kiến chèn minh họa; bản gốc chưa có hình nhúng.')
p.paragraph_format.first_line_indent=Cm(0)
for n,t,k in captions['figure']:
    p=insert(f'Hình {n}. {t}')
    p.paragraph_format.first_line_indent=Cm(0)
    p.paragraph_format.space_after=Pt(2)
    p.paragraph_format.tab_stops.add_tab_stop(Cm(15.1),WD_TAB_ALIGNMENT.RIGHT)
    p.add_run('\t')
    add_field(p.add_run(),f'PAGEREF {k} \\h','')
page_break()
title('DANH MỤC TỪ VIẾT TẮT',True)
for line in ('A* — Thuật toán tìm đường toàn cục theo hàm chi phí và heuristic.',
             'DWA — Dynamic Window Approach: phương pháp cửa sổ động.',
             'TEB — Timed Elastic Band: dải đàn hồi có tham số thời gian.',
             'ROS 2 — Robot Operating System 2.',
             'URDF — Unified Robot Description Format.',
             'HMI — Human–Machine Interface: giao diện người–máy.',
             'ODE — Open Dynamics Engine, bộ giải vật lý của Gazebo.',
             'RK4 — Runge–Kutta bậc bốn.',
             'RWD — Rear-Wheel Drive: dẫn động hai bánh sau.'):
    p=insert(line);p.paragraph_format.first_line_indent=Cm(0)
page_break()
title('MỞ ĐẦU',True)
insert('Robot di động kiểu ô tô với hai bánh sau dẫn động và hai bánh trước đánh lái theo nguyên lý Ackermann là đối tượng nghiên cứu phù hợp để khảo sát quan hệ giữa cơ cấu chấp hành, lực tiếp xúc bánh–đường và chuyển động trên địa hình biến thiên. Việc thiết lập mô hình động lực học đóng vai trò quan trọng trong tính toán gia tốc, lựa chọn tín hiệu điều khiển và xây dựng quỹ đạo có khả năng thực hiện.')
insert('Thuyết minh tập trung xây dựng mô hình động học, động lực học robot (1,1) theo phương pháp Newton–Euler; nghiên cứu hệ thống dẫn đường kết hợp A* với DWA hoặc TEB; và trình bày quá trình triển khai mô phỏng trên MATLAB và ROS 2/Gazebo. Nội dung được tổ chức thành năm chương: tổng quan, mô hình toán, hệ thống dẫn đường, mô phỏng MATLAB và mô phỏng ROS 2/Gazebo.')

# Audit and output. Original file stays untouched on GitHub.
doc.core_properties.title='Động lực học và hệ thống dẫn đường robot di động (1,1)'
doc.core_properties.subject='Thuyết minh MATLAB ROS2 Gazebo Ackermann'
doc.save(OUTPUT)
check=Document(OUTPUT)
assert len(check.tables)==len(doc.tables)==5
assert len(eq_report)>=110, ('too few numbered equations',len(eq_report))
assert len(captions['table'])==5, captions['table']
report={'original_paragraphs':ORIGINAL,'new_paragraphs':len(check.paragraphs),
        'tables':len(check.tables),'figure_placeholders':len(captions['figure']),
        'equations':len(eq_report),'equations_by_chapter':dict(eq_sequence),
        'table_captions':captions['table'],'figure_captions':captions['figure'],
        'output_bytes':OUTPUT.stat().st_size,
        'math_converted':sum(1 for x in eq_report if x['latex'])}
Path('docx_format_audit.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
print('FORMAT_REPORT',json.dumps({k:v for k,v in report.items() if k not in ('table_captions','figure_captions')},ensure_ascii=False))
print('OUTPUT',OUTPUT)
,p.text)
    if not number or number.group(1) not in merge_lines:continue
    key=number.group(1)
    current=p._p
    earlier=[]
    for _ in range(merge_lines[key]):
        node=current.getprevious()
        if node is None or node.tag!=qn('w:p'):break
        previous=DocxParagraph(node,p._parent)
        formula=previous.text.strip()
        if '=' not in formula or len(formula)>155:break
        earlier.append((node,formula))
        current=node
    if len(earlier)!=merge_lines[key]:continue
    own=re.sub(r'\s*\t\('+re.escape(key)+r'\)\s*
bookmark_id=200
captions={'table':[],'figure':[]}
def bookmark(paragraph,name):
    global bookmark_id
    bookmark_id+=1
    start=OxmlElement('w:bookmarkStart')
    start.set(qn('w:id'),str(bookmark_id))
    start.set(qn('w:name'),name)
    end=OxmlElement('w:bookmarkEnd')
    end.set(qn('w:id'),str(bookmark_id))
    paragraph._p.insert(0,start)
    paragraph._p.append(end)
    return name

figure_pat=re.compile(r'\[(?:Chèn Hình|Vị trí chèn Hình)\s+(\d+)\.(\d+)\s*:\s*(.*?)\]\s*',re.I|re.S)
table_pat=re.compile(r'^\s*Bảng\s+([1-5])\.(\d+)\.\s*(.*?)\s*$',re.I|re.S)
figcount=defaultdict(int)
tabcount=defaultdict(int)
chapter=0
for p in list(doc.paragraphs):
    t=p.text.strip()
    h=re.match(r'^CHƯƠNG\s+([1-5])\.',t,re.I)
    if h:chapter=int(h.group(1))
    mm=table_pat.match(t)
    if mm and chapter:
        tabcount[chapter]+=1
        number=f'{chapter}.{tabcount[chapter]}'
        title=mm.group(3).strip()
        p.text=f'Bảng {number}. {title}'
        p.style=doc.styles['Caption Table']
        p.alignment=WD_ALIGN_PARAGRAPH.CENTER
        key=bookmark(p,'tbl_'+number.replace('.','_'))
        captions['table'].append((number,title,key))
    else:
        mf=figure_pat.search(t)
        if mf and chapter:
            figcount[chapter]+=1
            number=f'{chapter}.{figcount[chapter]}'
            title=mf.group(3).strip().rstrip('.')
            title=re.sub(r'(?<![A-Za-z])A(?=\s|[–—-])', 'A*', title) if ('tuyến A' in title or 'thuật toán A' in title or 'hệ thống A' in title) else title
            p.text=f'Hình {number}. {title} [Vị trí bổ sung hình minh họa]'
            p.style=doc.styles['Caption Figure']
            p.alignment=WD_ALIGN_PARAGRAPH.CENTER
            for run in p.runs:
                run.font.italic=True
            key=bookmark(p,'fig_'+number.replace('.','_'))
            captions['figure'].append((number,title,key))

# Format actual tables in place, never rebuild/copy data.
from docx.enum.table import WD_ROW_HEIGHT_RULE
for tab in doc.tables:
    tab.alignment=WD_TABLE_ALIGNMENT.CENTER
    tab.autofit=True
    for i,row in enumerate(tab.rows):
        if i==0:
            trPr=row._tr.get_or_add_trPr()
            repeat=OxmlElement('w:tblHeader');repeat.set(qn('w:val'),'true');trPr.append(repeat)
        for cell in row.cells:
            cell.vertical_alignment=WD_CELL_VERTICAL_ALIGNMENT.CENTER
            if i==0 or (i%2==0):
                tcPr=cell._tc.get_or_add_tcPr()
                sh=OxmlElement('w:shd')
                sh.set(qn('w:fill'),'23486B' if i==0 else 'EDF2F6')
                tcPr.append(sh)
            for par in cell.paragraphs:
                par.paragraph_format.space_after=Pt(2)
                par.paragraph_format.first_line_indent=Cm(0)
                for run in par.runs:
                    run.font.name=font_name
                    run.font.size=Pt(10.5)
                    if i==0:
                        run.font.bold=True
                        run.font.color.rgb=RGBColor(255,255,255)

# Header/footer and A4 format.
for sec in doc.sections:
    sec.page_width=Cm(21)
    sec.page_height=Cm(29.7)
    sec.top_margin=Cm(1.9)
    sec.bottom_margin=Cm(1.9)
    sec.left_margin=Cm(3)
    sec.right_margin=Cm(2)
    sec.header_distance=Cm(1.1)
    sec.footer_distance=Cm(1.0)
    head=sec.header.paragraphs[0] if sec.header.paragraphs else sec.header.add_paragraph()
    head.text='THUYẾT MINH ROBOT DI ĐỘNG (1,1)  |  MATLAB – ROS 2/GAZEBO'
    head.alignment=WD_ALIGN_PARAGRAPH.RIGHT
    for run in head.runs:set_font(run.font,8.5,False,gray)
    foot=sec.footer.paragraphs[0] if sec.footer.paragraphs else sec.footer.add_paragraph()
    foot.text='CHUYÊN ĐỀ ĐỘNG LỰC HỌC VÀ DẪN ĐƯỜNG'
    foot.alignment=WD_ALIGN_PARAGRAPH.RIGHT
    r=foot.add_run('  •  Trang ')
    r.font.size=Pt(8.5)
    add_field(foot.add_run(),'PAGE','1')
    for run in foot.runs:
        run.font.name=font_name;run.font.size=Pt(8.5);run.font.color.rgb=gray

# Insert rebuilt academic front matter before the original Chapter 1.
anchor=doc.paragraphs[0]._p
def insert(text='',style=None):
    p=doc.add_paragraph(style=style)
    p.text=text
    anchor.addprevious(p._p)
    return p
def title(text,first=False):
    p=insert(text,'Heading 1')
    p.paragraph_format.page_break_before=not first
    return p
def page_break():
    p=insert()
    p.add_run().add_break(WD_BREAK.PAGE)
    return p

p=insert('THUYẾT MINH CHUYÊN ĐỀ')
p.alignment=WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_before=Pt(90)
for r in p.runs:set_font(r.font,17,True,navy)
p=insert('NGHIÊN CỨU MÔ HÌNH ĐỘNG LỰC HỌC VÀ HỆ THỐNG DẪN ĐƯỜNG CHO ROBOT DI ĐỘNG (1,1)')
p.alignment=WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_before=Pt(32)
for r in p.runs:set_font(r.font,18,True,navy)
p=insert('MÔ PHỎNG TRÊN MATLAB VÀ ROS 2 / GAZEBO')
p.alignment=WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_before=Pt(20)
for r in p.runs:set_font(r.font,15,True)
p=insert('Đối tượng: Robot Ackermann bốn bánh, hai bánh sau dẫn động, hai bánh trước đánh lái.')
p.alignment=WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_before=Pt(36)
p=insert('Hà Nội, 2026')
p.alignment=WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_before=Pt(100)
page_break()
p=title('MỤC LỤC',True)
p=insert()
p.paragraph_format.first_line_indent=Cm(0)
add_field(p.add_run(),'TOC \\o "1-2" \\h \\z \\u','Cập nhật mục lục: Ctrl+A, F9 trong Microsoft Word.')
page_break()
title('DANH MỤC CÁC BẢNG',True)
for n,t,k in captions['table']:
    p=insert(f'Bảng {n}. {t}')
    p.paragraph_format.first_line_indent=Cm(0)
    p.paragraph_format.tab_stops.add_tab_stop(Cm(15.1),WD_TAB_ALIGNMENT.RIGHT)
    p.add_run('\t')
    add_field(p.add_run(),f'PAGEREF {k} \\h','')
page_break()
title('DANH MỤC CÁC HÌNH VẼ',True)
p=insert('Các hình dưới đây là vị trí dự kiến chèn minh họa; bản gốc chưa có hình nhúng.')
p.paragraph_format.first_line_indent=Cm(0)
for n,t,k in captions['figure']:
    p=insert(f'Hình {n}. {t}')
    p.paragraph_format.first_line_indent=Cm(0)
    p.paragraph_format.space_after=Pt(2)
    p.paragraph_format.tab_stops.add_tab_stop(Cm(15.1),WD_TAB_ALIGNMENT.RIGHT)
    p.add_run('\t')
    add_field(p.add_run(),f'PAGEREF {k} \\h','')
page_break()
title('DANH MỤC TỪ VIẾT TẮT',True)
for line in ('A* — Thuật toán tìm đường toàn cục theo hàm chi phí và heuristic.',
             'DWA — Dynamic Window Approach: phương pháp cửa sổ động.',
             'TEB — Timed Elastic Band: dải đàn hồi có tham số thời gian.',
             'ROS 2 — Robot Operating System 2.',
             'URDF — Unified Robot Description Format.',
             'HMI — Human–Machine Interface: giao diện người–máy.',
             'ODE — Open Dynamics Engine, bộ giải vật lý của Gazebo.',
             'RK4 — Runge–Kutta bậc bốn.',
             'RWD — Rear-Wheel Drive: dẫn động hai bánh sau.'):
    p=insert(line);p.paragraph_format.first_line_indent=Cm(0)
page_break()
title('MỞ ĐẦU',True)
insert('Robot di động kiểu ô tô với hai bánh sau dẫn động và hai bánh trước đánh lái theo nguyên lý Ackermann là đối tượng nghiên cứu phù hợp để khảo sát quan hệ giữa cơ cấu chấp hành, lực tiếp xúc bánh–đường và chuyển động trên địa hình biến thiên. Việc thiết lập mô hình động lực học đóng vai trò quan trọng trong tính toán gia tốc, lựa chọn tín hiệu điều khiển và xây dựng quỹ đạo có khả năng thực hiện.')
insert('Thuyết minh tập trung xây dựng mô hình động học, động lực học robot (1,1) theo phương pháp Newton–Euler; nghiên cứu hệ thống dẫn đường kết hợp A* với DWA hoặc TEB; và trình bày quá trình triển khai mô phỏng trên MATLAB và ROS 2/Gazebo. Nội dung được tổ chức thành năm chương: tổng quan, mô hình toán, hệ thống dẫn đường, mô phỏng MATLAB và mô phỏng ROS 2/Gazebo.')

# Audit and output. Original file stays untouched on GitHub.
doc.core_properties.title='Động lực học và hệ thống dẫn đường robot di động (1,1)'
doc.core_properties.subject='Thuyết minh MATLAB ROS2 Gazebo Ackermann'
doc.save(OUTPUT)
check=Document(OUTPUT)
assert len(check.tables)==len(doc.tables)==5
assert len(eq_report)>=110, ('too few numbered equations',len(eq_report))
assert len(captions['table'])==5, captions['table']
report={'original_paragraphs':ORIGINAL,'new_paragraphs':len(check.paragraphs),
        'tables':len(check.tables),'figure_placeholders':len(captions['figure']),
        'equations':len(eq_report),'equations_by_chapter':dict(eq_sequence),
        'table_captions':captions['table'],'figure_captions':captions['figure'],
        'output_bytes':OUTPUT.stat().st_size,
        'math_converted':sum(1 for x in eq_report if x['latex'])}
Path('docx_format_audit.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
print('FORMAT_REPORT',json.dumps({k:v for k,v in report.items() if k not in ('table_captions','figure_captions')},ensure_ascii=False))
print('OUTPUT',OUTPUT)
,'',p.text)
    exprs=[value for _,value in reversed(earlier)]+[own]
    for node,_ in earlier:node.getparent().remove(node)
    p.text='\n'.join(exprs)+'\t('+key+')'
    p.paragraph_format.first_line_indent=Cm(0)
    p.alignment=WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.tab_stops.add_tab_stop(Cm(15.1),WD_TAB_ALIGNMENT.RIGHT)

# Style all actual table captions and figure placeholders, with navigation bookmarks.
bookmark_id=200
captions={'table':[],'figure':[]}
def bookmark(paragraph,name):
    global bookmark_id
    bookmark_id+=1
    start=OxmlElement('w:bookmarkStart')
    start.set(qn('w:id'),str(bookmark_id))
    start.set(qn('w:name'),name)
    end=OxmlElement('w:bookmarkEnd')
    end.set(qn('w:id'),str(bookmark_id))
    paragraph._p.insert(0,start)
    paragraph._p.append(end)
    return name

figure_pat=re.compile(r'\[(?:Chèn Hình|Vị trí chèn Hình)\s+(\d+)\.(\d+)\s*:\s*(.*?)\]\s*',re.I|re.S)
table_pat=re.compile(r'^\s*Bảng\s+([1-5])\.(\d+)\.\s*(.*?)\s*$',re.I|re.S)
figcount=defaultdict(int)
tabcount=defaultdict(int)
chapter=0
for p in list(doc.paragraphs):
    t=p.text.strip()
    h=re.match(r'^CHƯƠNG\s+([1-5])\.',t,re.I)
    if h:chapter=int(h.group(1))
    mm=table_pat.match(t)
    if mm and chapter:
        tabcount[chapter]+=1
        number=f'{chapter}.{tabcount[chapter]}'
        title=mm.group(3).strip()
        p.text=f'Bảng {number}. {title}'
        p.style=doc.styles['Caption Table']
        p.alignment=WD_ALIGN_PARAGRAPH.CENTER
        key=bookmark(p,'tbl_'+number.replace('.','_'))
        captions['table'].append((number,title,key))
    else:
        mf=figure_pat.search(t)
        if mf and chapter:
            figcount[chapter]+=1
            number=f'{chapter}.{figcount[chapter]}'
            title=mf.group(3).strip().rstrip('.')
            title=re.sub(r'(?<![A-Za-z])A(?=\s|[–—-])', 'A*', title) if ('tuyến A' in title or 'thuật toán A' in title or 'hệ thống A' in title) else title
            p.text=f'Hình {number}. {title} [Vị trí bổ sung hình minh họa]'
            p.style=doc.styles['Caption Figure']
            p.alignment=WD_ALIGN_PARAGRAPH.CENTER
            for run in p.runs:
                run.font.italic=True
            key=bookmark(p,'fig_'+number.replace('.','_'))
            captions['figure'].append((number,title,key))

# Format actual tables in place, never rebuild/copy data.
from docx.enum.table import WD_ROW_HEIGHT_RULE
for tab in doc.tables:
    tab.alignment=WD_TABLE_ALIGNMENT.CENTER
    tab.autofit=True
    for i,row in enumerate(tab.rows):
        if i==0:
            trPr=row._tr.get_or_add_trPr()
            repeat=OxmlElement('w:tblHeader');repeat.set(qn('w:val'),'true');trPr.append(repeat)
        for cell in row.cells:
            cell.vertical_alignment=WD_CELL_VERTICAL_ALIGNMENT.CENTER
            if i==0 or (i%2==0):
                tcPr=cell._tc.get_or_add_tcPr()
                sh=OxmlElement('w:shd')
                sh.set(qn('w:fill'),'23486B' if i==0 else 'EDF2F6')
                tcPr.append(sh)
            for par in cell.paragraphs:
                par.paragraph_format.space_after=Pt(2)
                par.paragraph_format.first_line_indent=Cm(0)
                for run in par.runs:
                    run.font.name=font_name
                    run.font.size=Pt(10.5)
                    if i==0:
                        run.font.bold=True
                        run.font.color.rgb=RGBColor(255,255,255)

# Header/footer and A4 format.
for sec in doc.sections:
    sec.page_width=Cm(21)
    sec.page_height=Cm(29.7)
    sec.top_margin=Cm(1.9)
    sec.bottom_margin=Cm(1.9)
    sec.left_margin=Cm(3)
    sec.right_margin=Cm(2)
    sec.header_distance=Cm(1.1)
    sec.footer_distance=Cm(1.0)
    head=sec.header.paragraphs[0] if sec.header.paragraphs else sec.header.add_paragraph()
    head.text='THUYẾT MINH ROBOT DI ĐỘNG (1,1)  |  MATLAB – ROS 2/GAZEBO'
    head.alignment=WD_ALIGN_PARAGRAPH.RIGHT
    for run in head.runs:set_font(run.font,8.5,False,gray)
    foot=sec.footer.paragraphs[0] if sec.footer.paragraphs else sec.footer.add_paragraph()
    foot.text='CHUYÊN ĐỀ ĐỘNG LỰC HỌC VÀ DẪN ĐƯỜNG'
    foot.alignment=WD_ALIGN_PARAGRAPH.RIGHT
    r=foot.add_run('  •  Trang ')
    r.font.size=Pt(8.5)
    add_field(foot.add_run(),'PAGE','1')
    for run in foot.runs:
        run.font.name=font_name;run.font.size=Pt(8.5);run.font.color.rgb=gray

# Insert rebuilt academic front matter before the original Chapter 1.
anchor=doc.paragraphs[0]._p
def insert(text='',style=None):
    p=doc.add_paragraph(style=style)
    p.text=text
    anchor.addprevious(p._p)
    return p
def title(text,first=False):
    p=insert(text,'Heading 1')
    p.paragraph_format.page_break_before=not first
    return p
def page_break():
    p=insert()
    p.add_run().add_break(WD_BREAK.PAGE)
    return p

p=insert('THUYẾT MINH CHUYÊN ĐỀ')
p.alignment=WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_before=Pt(90)
for r in p.runs:set_font(r.font,17,True,navy)
p=insert('NGHIÊN CỨU MÔ HÌNH ĐỘNG LỰC HỌC VÀ HỆ THỐNG DẪN ĐƯỜNG CHO ROBOT DI ĐỘNG (1,1)')
p.alignment=WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_before=Pt(32)
for r in p.runs:set_font(r.font,18,True,navy)
p=insert('MÔ PHỎNG TRÊN MATLAB VÀ ROS 2 / GAZEBO')
p.alignment=WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_before=Pt(20)
for r in p.runs:set_font(r.font,15,True)
p=insert('Đối tượng: Robot Ackermann bốn bánh, hai bánh sau dẫn động, hai bánh trước đánh lái.')
p.alignment=WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_before=Pt(36)
p=insert('Hà Nội, 2026')
p.alignment=WD_ALIGN_PARAGRAPH.CENTER
p.paragraph_format.space_before=Pt(100)
page_break()
p=title('MỤC LỤC',True)
p=insert()
p.paragraph_format.first_line_indent=Cm(0)
add_field(p.add_run(),'TOC \\o "1-2" \\h \\z \\u','Cập nhật mục lục: Ctrl+A, F9 trong Microsoft Word.')
page_break()
title('DANH MỤC CÁC BẢNG',True)
for n,t,k in captions['table']:
    p=insert(f'Bảng {n}. {t}')
    p.paragraph_format.first_line_indent=Cm(0)
    p.paragraph_format.tab_stops.add_tab_stop(Cm(15.1),WD_TAB_ALIGNMENT.RIGHT)
    p.add_run('\t')
    add_field(p.add_run(),f'PAGEREF {k} \\h','')
page_break()
title('DANH MỤC CÁC HÌNH VẼ',True)
p=insert('Các hình dưới đây là vị trí dự kiến chèn minh họa; bản gốc chưa có hình nhúng.')
p.paragraph_format.first_line_indent=Cm(0)
for n,t,k in captions['figure']:
    p=insert(f'Hình {n}. {t}')
    p.paragraph_format.first_line_indent=Cm(0)
    p.paragraph_format.space_after=Pt(2)
    p.paragraph_format.tab_stops.add_tab_stop(Cm(15.1),WD_TAB_ALIGNMENT.RIGHT)
    p.add_run('\t')
    add_field(p.add_run(),f'PAGEREF {k} \\h','')
page_break()
title('DANH MỤC TỪ VIẾT TẮT',True)
for line in ('A* — Thuật toán tìm đường toàn cục theo hàm chi phí và heuristic.',
             'DWA — Dynamic Window Approach: phương pháp cửa sổ động.',
             'TEB — Timed Elastic Band: dải đàn hồi có tham số thời gian.',
             'ROS 2 — Robot Operating System 2.',
             'URDF — Unified Robot Description Format.',
             'HMI — Human–Machine Interface: giao diện người–máy.',
             'ODE — Open Dynamics Engine, bộ giải vật lý của Gazebo.',
             'RK4 — Runge–Kutta bậc bốn.',
             'RWD — Rear-Wheel Drive: dẫn động hai bánh sau.'):
    p=insert(line);p.paragraph_format.first_line_indent=Cm(0)
page_break()
title('MỞ ĐẦU',True)
insert('Robot di động kiểu ô tô với hai bánh sau dẫn động và hai bánh trước đánh lái theo nguyên lý Ackermann là đối tượng nghiên cứu phù hợp để khảo sát quan hệ giữa cơ cấu chấp hành, lực tiếp xúc bánh–đường và chuyển động trên địa hình biến thiên. Việc thiết lập mô hình động lực học đóng vai trò quan trọng trong tính toán gia tốc, lựa chọn tín hiệu điều khiển và xây dựng quỹ đạo có khả năng thực hiện.')
insert('Thuyết minh tập trung xây dựng mô hình động học, động lực học robot (1,1) theo phương pháp Newton–Euler; nghiên cứu hệ thống dẫn đường kết hợp A* với DWA hoặc TEB; và trình bày quá trình triển khai mô phỏng trên MATLAB và ROS 2/Gazebo. Nội dung được tổ chức thành năm chương: tổng quan, mô hình toán, hệ thống dẫn đường, mô phỏng MATLAB và mô phỏng ROS 2/Gazebo.')

# Audit and output. Original file stays untouched on GitHub.
doc.core_properties.title='Động lực học và hệ thống dẫn đường robot di động (1,1)'
doc.core_properties.subject='Thuyết minh MATLAB ROS2 Gazebo Ackermann'
doc.save(OUTPUT)
check=Document(OUTPUT)
assert len(check.tables)==len(doc.tables)==5
assert len(eq_report)>=110, ('too few numbered equations',len(eq_report))
assert len(captions['table'])==5, captions['table']
report={'original_paragraphs':ORIGINAL,'new_paragraphs':len(check.paragraphs),
        'tables':len(check.tables),'figure_placeholders':len(captions['figure']),
        'equations':len(eq_report),'equations_by_chapter':dict(eq_sequence),
        'table_captions':captions['table'],'figure_captions':captions['figure'],
        'output_bytes':OUTPUT.stat().st_size,
        'math_converted':sum(1 for x in eq_report if x['latex'])}
Path('docx_format_audit.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
print('FORMAT_REPORT',json.dumps({k:v for k,v in report.items() if k not in ('table_captions','figure_captions')},ensure_ascii=False))
print('OUTPUT',OUTPUT)
