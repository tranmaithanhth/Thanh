from docx import Document
from collections import Counter
import json, re

def typ(v):
    if v is None: return None
    return str(v)
def fnt(font):
    return {'name':font.name,'size_pt':font.size.pt if font.size else None,'bold':font.bold,
            'italic':font.italic,'color':str(font.color.rgb) if font.color and font.color.rgb else None}
def pf(par):
    f=par.paragraph_format
    return {'style':par.style.name,'text':par.text[:100],
            'alignment':typ(par.alignment),'spacing':typ(f.line_spacing),
            'spacing_rule':typ(f.line_spacing_rule),
            'space_before_pt':f.space_before.pt if f.space_before else None,
            'space_after_pt':f.space_after.pt if f.space_after else None,
            'left_indent_cm':f.left_indent.cm if f.left_indent else None,
            'right_indent_cm':f.right_indent.cm if f.right_indent else None,
            'first_line_indent_cm':f.first_line_indent.cm if f.first_line_indent else None,
            'run_fonts':[(r.text[:35],fnt(r.font)) for r in par.runs[:3]]}
def inspect(path):
    d=Document(path)
    items=[]
    for style in ['Normal','Heading 1','Heading 2','Heading 3','Normal (Web)','toc 1','toc 2']:
        if style in d.styles:
            st=d.styles[style]
            fmt=st.paragraph_format
            items.append([style,{'font':fnt(st.font),'line_spacing':typ(fmt.line_spacing),
                  'line_spacing_rule':typ(fmt.line_spacing_rule),'space_before':typ(fmt.space_before),
                  'space_after':typ(fmt.space_after),'first_line':typ(fmt.first_line_indent),
                  'alignment':typ(fmt.alignment)}])
    sample=[]
    for k in [0,1,2,46,47,82,83,86,92,93,94,95,98,118,154,169,180,193,215,243,335,426,436,471,788,793,805,893,936,1059]:
        if k<len(d.paragraphs):sample.append((k,pf(d.paragraphs[k])))
    sections=[{'page_width_cm':s.page_width.cm,'page_height_cm':s.page_height.cm,
               'left_margin_cm':s.left_margin.cm,'right_margin_cm':s.right_margin.cm,
               'top_margin_cm':s.top_margin.cm,'bottom_margin_cm':s.bottom_margin.cm,
               'header_distance_cm':s.header_distance.cm if s.header_distance else None,
               'footer_distance_cm':s.footer_distance.cm if s.footer_distance else None,
               'different_first_page_header_footer':s.different_first_page_header_footer}
              for s in d.sections]
    table=[]
    for i,t in enumerate(d.tables):
        p=t.cell(0,0).paragraphs[0]
        table.append({'i':i,'style':t.style.name,'header':pf(p),'tbl_width':str(t.columns[0].width)})
    return {'file':path,'paras':len(d.paragraphs),'styles':items,
            'sections':sections,'sample':sample,'tables':table,
            'counts':Counter(p.style.name for p in d.paragraphs)}
for path in ['chuyen_de 1.docx','chuyen_de_1_da_chinh_sua.docx']:
    print('INSPECT',json.dumps(inspect(path),default=str,ensure_ascii=False))

for path in ['chuyen_de 1.docx','chuyen_de_1_da_chinh_sua.docx']:
    d=Document(path)
    for i,p in enumerate(d.paragraphs):
        if p._p.xpath('./w:pPr/w:sectPr'):
            print('SECTION_BREAK',path,i,repr(p.text[:100]))
    for i,s in enumerate(d.sections):
        print('SECTION_CONTENT',path,i, 'HEADER',repr(' | '.join(p.text for p in s.header.paragraphs)), 'FOOTER',repr(' | '.join(p.text for p in s.footer.paragraphs)), 'HEADER_LINK',s.header.is_linked_to_previous,'FOOTER_LINK',s.footer.is_linked_to_previous)

# Scientific review requested: exact slope equations and nearby source prose.
from docx.oxml.ns import qn
doc=Document("chuyen_de_1_hieu_dinh_giu_dinh_dang_goc.docx")
terms=('độ dốc', 'địa hình', 'trọng lực', 'gradient', 'quán tính tương đương',
       'phản lực', 'lực kéo', 'lực cản', 'bám', 's =', 'ṡ', 'Fh', 'Fg', 'ψ̇', 'khả năng leo',
       'mô hình chuyển động', 'gia tốc', 'ma sát')
for idx,p in enumerate(doc.paragraphs):
    txt=p.text.strip()
    oms=p._p.xpath('.//m:oMath')
    mathtext=' | '.join(''.join(n.text or '' for n in om.iter(qn('m:t'))) for om in oms)
    txtcombined=(txt+' '+mathtext).strip()
    if (('(' in txt and any('('+str(ch)+'.'+str(j)+')' in txt for ch in (2,3,4,5) for j in range(1,67)) 
          and (idx<500 or idx>790)) or
        (any(term.lower() in txtcombined.lower() for term in terms)
          and (txtcombined.startswith('Fg') or txtcombined.startswith('Fh') or
              re.search(r'^(?:2\.2\.6|2\.3\.|4\.2\.4|5\.1\.3|5\.2\.5|5\.3\.3|5\.5\.5)',txtcombined) or
              'độ dốc' in txtcombined.lower() or 'trọng lực' in txtcombined.lower() or
              'phản lực' in txtcombined.lower() or
              'động lực học' in txtcombined.lower()))):
        print('SLOPE_DOC',idx,'TEXT',repr(txt[:270]),'MATH',repr(mathtext[:320]))
