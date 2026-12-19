"""Translate this manuscript's LaTeX into native Word objects using Pandoc."""
from copy import deepcopy
from dataclasses import dataclass
import json
from pathlib import Path
import re
import subprocess

try:
    from docx import Document
    from docx.enum.section import WD_SECTION
    from docx.enum.style import WD_STYLE_TYPE
    from docx.enum.table import WD_CELL_VERTICAL_ALIGNMENT, WD_TABLE_ALIGNMENT
    from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_TAB_ALIGNMENT
    from docx.oxml import OxmlElement
    from docx.oxml.ns import qn
    from docx.shared import Inches, Pt, RGBColor
    from PIL import Image
except ImportError as error:
    raise SystemExit(f'Word export requires python-docx and Pillow ({error}).') from error

PAGE_WIDTH = 612
PAGE_HEIGHT = 792
TEXT_WIDTH = 514                   # IEEEtran journal, US Letter
COLUMN_GAP = 12
COLUMN_WIDTH = (TEXT_WIDTH - COLUMN_GAP) / 2
LABEL = re.compile(r'\\label\{([^{}]+)\}')
NUMBER = r'(?:\\mbox\s*\{[^{}]+\}\d*|[^{}]+)'
FLOAT = re.compile(r'\\begin\{(table|figure)(\*?)\}(.*?)\\end\{\1\2\}', re.S)
GRAPHIC = re.compile(r'\\includegraphics(?:\[([^\]]*)\])?\{([^{}]+)\}')


@dataclass
class FloatLayout:
    wide: bool
    widths: tuple = ()
    figure_width: float = 0
    header_rows: int = 1
    keep_with_figure: bool = False
    keep_together: bool = False
    left_aligned_columns: tuple[int, ...] = ()


def strip_mbox(value):
    return re.sub(r'\\mbox\s*\{([^{}]+)\}', r'\1', value)


def read_latex(root, filename):
    path = root / filename
    if not path.suffix:
        path = path.with_suffix('.tex')
    source = re.sub(r'(?m)(?<!\\)%[^\n]*', '', path.read_text())
    return re.sub(r'\\input\{([^{}]+)\}', lambda match: read_latex(root, match[1]), source)


def unwrap(source, prefix, transform):
    """Transform a project's LaTeX formatting wrapper with balanced braces."""
    starts = list(re.finditer(prefix + r'\{', source))
    for match in reversed(starts):
        body_start = match.end()
        depth = 1
        for brace in re.finditer(r'(?<!\\)[{}]', source[body_start:]):
            depth += 1 if brace[0] == '{' else -1
            if not depth:
                end = body_start + brace.start()
                source = source[:match.start()] + transform(source[body_start:end]) + source[end + 1:]
                break
        else:
            raise ValueError(f'Unclosed LaTeX group near {match[0]}')
    return source


def latex_for_word(root, work, references, citations):
    source = read_latex(root, 'main.tex')
    source = source[source.index(r'\begin{document}'):]
    running_head = re.search(r'\\markboth\{([^{}]*)\}\{([^{}]*)\}', source)
    layouts = {}

    def prepare_float(match):
        kind, star, body = match.groups()
        label = LABEL.search(body)
        if label is None:
            raise ValueError(f'Add a label to the {kind} before exporting to Word.')
        layout = layouts[label[1]] = FloatLayout(bool(star))
        if label[1] == 'tab:experiment_settings':
            layout.left_aligned_columns = (1,)
        notes = []
        if kind == 'table':
            body = unwrap(body, r'\\resizebox\{[^{}]+\}\{[^{}]+\}', lambda content: content)
            body = unwrap(body, r'\\parbox\{[^{}]+\}', lambda content: notes.append(content) or '')
            body = unwrap(body, r'\\shortstack(?:\[[^\]]+\])?',
                          lambda content: content.replace(r'\\', ' WORDCELLBREAK '))
            layout.widths = tuple(float(value) for value in re.findall(
                r'p\{(\d*\.?\d+)\\(?:textwidth|columnwidth)\}', body))
            if r'\cmidrule' in body:
                layout.header_rows = 2
            body = re.sub(r'\\cmidrule(?:\([^)]*\))?\{[^{}]+\}', '', body)
            body = re.sub(r'\$([0-9.]+)\\pm([0-9.]+)\$', r'\1 ± \2', body)
            body = re.sub(r'\\multirow\{(\d+)\}\{\*\}\{', r'{WORDROWSPAN\1 ', body)
        else:
            graphic = GRAPHIC.search(body)
            if graphic is None:
                raise ValueError(f'No image in {label[1]}')
            width = re.search(r'width\s*=\s*(\d*\.?\d*)\\(textwidth|columnwidth|linewidth)', graphic[1] or '')
            if width:
                base = TEXT_WIDTH if width[2] == 'textwidth' or (star and width[2] == 'linewidth') else COLUMN_WIDTH
                layout.figure_width = float(width[1] or '1') * base
        block = rf'\begin{{{kind}}}' + body + rf'\end{{{kind}}}'
        for note in reversed(notes):
            block += '\n\n\\begin{quote}\n' + note + '\n\\end{quote}\n'
        return block

    source = FLOAT.sub(prepare_float, source)
    source = re.sub(r'\\markboth\{[^{}]*\}\{[^{}]*\}', '', source)
    source = source.replace(r'\clearpage', '\n\nWORDPAGEBREAK\n\n')
    source = source.replace(r'\left\lfloor', r'\lfloor').replace(r'\right\rfloor', r'\rfloor')
    source = re.sub(r'\\begin\{equation\*\}(.*?)\\end\{equation\*\}',
                    r'\\[\1 \\label{word:unnumbered}\\]', source, flags=re.S)
    # IEEE align assigns a separate number to each row in these top-level blocks.
    def expand_align(match):
        lines = [line.strip().replace('&', '') for line in re.split(r'\\\\', match[2]) if line.strip()]
        return '\n'.join('\\[' + re.sub(r'\\(?:notag|nonumber)', '', line)
                         + (r'\label{word:unnumbered}' if match[1] or re.search(r'\\(?:notag|nonumber)', line) else '')
                         + '\\]' for line in lines)

    source = re.sub(r'\\begin\{align(\*?)\}(.*?)\\end\{align\1\}', expand_align, source, flags=re.S)
    source = source.replace(r'\begin{thebibliography}{99}', r'\section{参考文献}')
    source = source.replace(r'\end{thebibliography}', '')
    source = re.sub(r'\\bibitem\{([^{}]+)\}', lambda m: f'\n\n[{citations[m[1]]}] ', source)

    def cite(match):
        numbers = sorted({int(citations[key.strip()]) for key in match[1].split(',')})
        chunks = []
        while numbers:
            first = last = numbers.pop(0)
            while numbers and numbers[0] == last + 1:
                last = numbers.pop(0)
            chunks.append(f'[{first}]–[{last}]' if last > first + 1 else
                          f'[{first}], [{last}]' if last != first else f'[{first}]')
        return ', '.join(chunks)

    source = re.sub(r'\\cite\{([^{}]+)\}', cite, source)
    source = re.sub(r'\\(eqref|ref)\{([^{}]+)\}',
                    lambda m: f'({references[m[2]]})' if m[1] == 'eqref' else references[m[2]], source)

    def image_path(match):
        asset = root / match[2]
        if not asset.is_file() and not asset.suffix:
            asset = next(asset.with_suffix(ext) for ext in ('.pdf', '.png', '.jpg') if asset.with_suffix(ext).is_file())
        if asset.suffix.lower() == '.pdf':
            target = work / f'figure-{len(list(work.glob("figure-*.png")))}'
            subprocess.run(['pdftoppm', '-f', '1', '-l', '1', '-r', '240', '-singlefile', '-png',
                            str(asset), str(target)], check=True)
            asset = target.with_suffix('.png')
        return r'\includegraphics{' + str(asset.relative_to(work) if asset.is_relative_to(work) else asset) + '}'

    return GRAPHIC.sub(image_path, source), layouts, running_head[1] if running_head else ''


def node(kind, value):
    return {'t': kind, 'c': value}


def paragraph(text):
    return node('Para', [node('Str', text)])


def style(name, *blocks):
    return node('Div', [['', [], [['custom-style', name]]], list(blocks)])


def normalize_aligned_latex(latex):
    def align(match):
        rows = re.split(r'\\\\', match[1].strip())
        if all(row.lstrip().startswith('&') for row in rows):
            return r'\begin{array}{l}' + r'\\'.join(row.lstrip()[1:] for row in rows) + r'\end{array}'
        if '={}&' in match[1]:
            return ' '.join(row.replace('={}&', '=').replace('&', '').strip() for row in rows)
        return match[0]

    return re.sub(r'\\begin\{aligned\}(.*?)\\end\{aligned\}', align, latex, flags=re.S)


def convert_cell_breaks(value):
    if isinstance(value, dict):
        for child in value.values():
            convert_cell_breaks(child)
    elif isinstance(value, list):
        for i, child in enumerate(value):
            if child == node('Str', 'WORDCELLBREAK'):
                value[i] = {'t': 'LineBreak'}
            else:
                convert_cell_breaks(child)


def block_label(block):
    if block['t'] in ('Figure', 'Div'):
        return block['c'][0][0]
    if block['t'] == 'Header':
        return block['c'][1][0]
    return None


def group_method_figures(blocks, pages):
    paired = []
    for figure, anchor in (
        ('fig:system_architecture', 'tab:module_interfaces'),
        ('fig:welford_update', 'fig:wall_gap_classification'),
        ('fig:evidence_and_nodes', 'fig:interval_update_and_reuse'),
    ):
        if figure not in pages or pages[figure] != pages.get(anchor):
            continue
        positions = {block_label(block): i for i, block in enumerate(blocks)}
        start, end = positions[figure], positions[anchor]
        if start < end and all(block['t'] in ('Para', 'Header') for block in blocks[start + 1:end]):
            blocks.insert(end - 1, blocks.pop(start))
            if anchor.startswith('fig:'):
                paired.append(figure)
    positions = {block_label(block): i for i, block in enumerate(blocks)}
    if 'fig:observer_selection' in positions:
        pos = positions['fig:observer_selection']
        end = next((i for i in range(pos + 1, len(blocks)) if blocks[i]['t'] == 'Header'), None)
        if end is not None and all(block['t'] == 'Para' for block in blocks[pos + 1:end]):
            blocks.insert(end - 1, blocks.pop(pos))
    positions = {block_label(block): i for i, block in enumerate(blocks)}
    if ('tab:astar_reuse' in pages and 'fig:online_interval_astar' in pages and
            pages['tab:astar_reuse'] < pages['fig:online_interval_astar']):
        start, end = positions['tab:astar_reuse'], positions['fig:online_interval_astar']
        if end < start:
            blocks.insert(end, blocks.pop(start))
    return paired


def arrange_experiment_floats(blocks, pages):
    """Reproduce the PDF's float order while keeping prose in source order."""
    labels = (
        'tab:formal_comparison', 'fig:formal_flat', 'subsec:experiment_single_run',
        'subsec:experiment_planning_cost',
    )
    positions = {block_label(block): i for i, block in enumerate(blocks)}
    if not all(label in positions for label in labels):
        return
    table, plots, begin, end = (positions[label] for label in labels)
    if not table < plots < begin < end:
        return
    if (pages.get('tab:formal_comparison') != pages.get('fig:formal_flat') or
            pages.get('fig:experiment_measured_coverage') != pages.get('tab:experiment_time_distance')):
        return
    notes_end = table + 1
    while notes_end < plots and blocks[notes_end]['t'] == 'BlockQuote':
        notes_end += 1
    single_run = blocks[begin:end]
    if any(block['t'] not in ('Header', 'Para', 'Div', 'BlockQuote', 'Figure') for block in single_run):
        return
    discussion = [block for block in single_run if block['t'] in ('Header', 'Para')]
    tables = [block for block in single_run if block['t'] in ('Div', 'BlockQuote')]
    figures = [block for block in single_run if block['t'] == 'Figure']
    blocks[table:end] = (blocks[notes_end:plots] + discussion + blocks[table:notes_end]
                         + blocks[plots:begin] + figures + tables)


def word_blocks(tree, layouts, references, headings, work):
    heading_numbers = iter(headings)
    found = {}
    equation = 0
    equation_numbers = set()
    table_layouts = []
    abstract = tree['meta'].pop('abstract')['c']
    abstract[0]['c'].insert(0, node('Str', '摘要——'))
    blocks = [paragraph('WORDTWO'), style('Abstract', *abstract)]

    def convert(block):
        nonlocal equation
        kind, content = block['t'], block.get('c')
        if kind == 'Div':
            label, classes, _ = content[0]
            if 'IEEEkeywords' in classes:
                keywords = content[1][0]
                keywords['c'].insert(0, node('Str', '关键词——'))
                return [style('Abstract', keywords)]
            if label in layouts:
                layout = found[label] = layouts[label]
                table = next(child for child in content[1] if child['t'] == 'Table')
                caption = table['c'][1][1][0]['c']
                table['c'][1] = [None, []]
                title = node('Para', [node('Str', f'表 {references[label]}'), {'t': 'LineBreak'}, *caption])
                table_layouts.append(layout)
                caption_style = ('Comparison Caption' if len(table['c'][2]) > 12 else
                                 'Wide Table Caption' if layout.wide else 'Table Caption')
                return [style(caption_style, title), table]
            return [child for b in content[1] for child in convert(b)]
        if kind == 'Figure':
            label = content[0][0]
            layout = found[label] = layouts[label]
            image = content[2][0]['c'][0]
            with Image.open(work / image['c'][2][0]) as picture:
                width, height = picture.size
            maximum = TEXT_WIDTH if layout.wide else COLUMN_WIDTH
            size = min(layout.figure_width or maximum, maximum, 580 * width / height)
            image['c'][0][2] = [['width', f'{size / 72:.5f}in']]
            image['c'][1] = [node('Str', f'图 {references[label]}')]
            caption = node('Para', [node('Str', f'图 {references[label]}．'), *content[1][1][0]['c']])
            return [style('Wide Figure' if layout.wide else 'Figure Image', node('Para', [image])),
                    style('Caption', caption)]
        if kind == 'Header':
            number = next(heading_numbers, None)
            if number is not None:
                label = content[1][0]
                if label in references and references[label] != number:
                    raise ValueError(f'Heading order differs from LaTeX at {label}.')
                prefix = number + ('. ' if content[0] == 1 else '　')
                content[2].insert(0, node('Str', prefix))
            return [block]
        if kind == 'BlockQuote':
            return [style('Table Note', *content)]
        if kind != 'Para' or not content:
            return [block]
        if content[0]['t'] == 'Str' and re.fullmatch(r'\[\d+\]', content[0]['c']):
            return [style('Bibliography', block)]
        output, inline = [], []
        for item in content:
            if item['t'] != 'Math' or item['c'][0]['t'] != 'DisplayMath':
                inline.append(item)
                continue
            if any(value['t'] not in ('SoftBreak', 'Space') for value in inline):
                output.append(node('Para', inline))
            inline = []
            latex = item['c'][1]
            latex = normalize_aligned_latex(latex)
            labels = LABEL.findall(latex)
            if 'word:unnumbered' not in labels:
                equation += 1
                if any(references[label] != str(equation) for label in labels):
                    raise ValueError(f'Equation order differs from LaTeX at {labels}.')
                equation_numbers.update(labels)
                latex = LABEL.sub('', latex).strip() + rf'\qquad\text{{({equation})}}'
            else:
                latex = LABEL.sub('', latex).strip()
            output.append(style('Equation', node('Para', [node('Math', [item['c'][0], latex])])))
        if any(value['t'] not in ('SoftBreak', 'Space') for value in inline):
            output.append(node('Para', inline))
        return output

    blocks.extend(child for block in tree['blocks'] for child in convert(block))
    missing_equations = {label for label in references if label.startswith('eq:')} - equation_numbers
    if layouts.keys() != found.keys() or missing_equations or next(heading_numbers, None) is not None:
        raise ValueError(f'Unconverted manuscript content: floats {layouts.keys() - found.keys()}, equations {missing_equations}.')
    tree['blocks'] = blocks
    convert_cell_breaks(blocks)
    return table_layouts, equation


def add(parent, tag, attributes=()):
    element = OxmlElement(tag)
    for key, value in attributes:
        element.set(qn(key), str(value))
    parent.append(element)
    return element


def typography(document, running_head):
    styles = {style.name.casefold(): style for style in document.styles}
    for name, size in {
        'Normal': 10, 'Title': 25, 'Heading 1': 10, 'Heading 2': 10, 'Heading 3': 10,
        'Abstract': 9, 'Caption': 8, 'Table Caption': 8, 'Wide Table Caption': 8, 'Comparison Caption': 8,
        'Figure Image': 8, 'Wide Figure': 8, 'Table Note': 7.5, 'Equation': 9.5, 'Bibliography': 8,
    }.items():
        style = styles.get(name.casefold())
        if style is None:
            style = document.styles.add_style(name, WD_STYLE_TYPE.PARAGRAPH)
            styles[name.casefold()] = style
        style.font.name = 'TeX Gyre Termes'
        style.font.size = Pt(size)
        style.font.color.rgb = RGBColor(0, 0, 0)
        fonts = style._element.get_or_add_rPr().rFonts
        for key in ('asciiTheme', 'hAnsiTheme', 'eastAsiaTheme', 'cstheme', 'csTheme'):
            fonts.attrib.pop(qn('w:' + key), None)
        fonts.set(qn('w:eastAsia'), 'Noto Serif CJK SC')
        style.paragraph_format.space_after = Pt(0)
        style.paragraph_format.space_before = Pt(0)
        style.paragraph_format.line_spacing = Pt(size + 3.5)
        style.paragraph_format.first_line_indent = Pt(0)
    for name in ('Normal', 'Abstract'):
        fmt = styles[name.casefold()].paragraph_format
        fmt.first_line_indent = Pt(18)
        fmt.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
    document.styles['Abstract'].font.bold = True
    document.styles['Title'].font.bold = False
    styles['caption'].font.italic = False
    fmt = document.styles['Title'].paragraph_format
    fmt.alignment = WD_ALIGN_PARAGRAPH.CENTER
    fmt.line_spacing = Pt(37)
    fmt.space_after = Pt(31)
    for name in ('Heading 1', 'Heading 2', 'Heading 3'):
        style = styles[name.casefold()]
        style.font.bold = False
        style.font.italic = name != 'Heading 1'
        style.paragraph_format.keep_with_next = True
        style.paragraph_format.space_before = Pt(10 if name == 'Heading 1' else 4)
        style.paragraph_format.space_after = Pt(4 if name == 'Heading 1' else 1)
    styles['heading 1'].paragraph_format.alignment = WD_ALIGN_PARAGRAPH.CENTER
    for name in ('Table Caption', 'Wide Table Caption', 'Comparison Caption', 'Figure Image', 'Wide Figure', 'Caption', 'Equation'):
        fmt = styles[name.casefold()].paragraph_format
        if name != 'Caption':
            fmt.alignment = WD_ALIGN_PARAGRAPH.CENTER
        fmt.keep_with_next = name in ('Table Caption', 'Wide Table Caption', 'Comparison Caption', 'Figure Image', 'Wide Figure')
        fmt.keep_together = True
        fmt.space_before = Pt(5)
        fmt.space_after = Pt(4)
    # Exact text leading can crop drawings or tall native maths.
    for name in ('Equation', 'Figure Image', 'Wide Figure'):
        styles[name.casefold()].paragraph_format.line_spacing = 1.04
    fmt = document.styles['Bibliography'].paragraph_format
    fmt.left_indent = Pt(20)
    fmt.first_line_indent = Pt(-20)
    fmt.line_spacing = Pt(10.4)
    fmt.space_after = Pt(1)
    fmt.keep_together = True
    styles['table note'].paragraph_format.space_after = Pt(4)
    header = document.sections[0].header.paragraphs[0]
    header.style = document.styles['Normal']
    header.paragraph_format.first_line_indent = Pt(0)
    header.paragraph_format.tab_stops.add_tab_stop(Pt(TEXT_WIDTH), WD_TAB_ALIGNMENT.RIGHT)
    header.add_run(running_head + '\t').font.size = Pt(7)
    field = add(header._p, 'w:fldSimple', [('w:instr', ' PAGE ')])
    run = add(field, 'w:r')
    add(add(run, 'w:rPr'), 'w:sz', [('w:val', 14)])
    add(run, 'w:t').text = '1'


def page(section, columns):
    section.page_width = Pt(PAGE_WIDTH)
    section.page_height = Pt(PAGE_HEIGHT)
    section.top_margin = Pt(60)
    section.bottom_margin = Pt(56)
    section.left_margin = section.right_margin = Pt((PAGE_WIDTH - TEXT_WIDTH) / 2)
    section.header_distance = Pt(24)
    columns_el = section._sectPr.find(qn('w:cols'))
    if columns_el is None:
        columns_el = add(section._sectPr, 'w:cols')
    columns_el.set(qn('w:num'), str(columns))
    columns_el.set(qn('w:space'), str(COLUMN_GAP * 20))
    grid = section._sectPr.find(qn('w:docGrid'))
    if grid is not None:
        section._sectPr.remove(grid)


def set_sections(document):
    page(document.sections[0], 1)
    current = 1
    body_columns = 1
    desired = 1
    paragraphs = {p._p: p for p in document.paragraphs}
    for element in list(document._element.body):
        if element.tag == qn('w:tbl'):
            continue
        paragraph = paragraphs.get(element)
        if paragraph is None:
            continue
        if paragraph.text == 'WORDTWO':
            body_columns = 2
            paragraph._p.getparent().remove(paragraph._p)
            continue
        if paragraph.text == 'WORDPAGEBREAK':
            paragraph.clear()
            paragraph.paragraph_format.space_after = Pt(0)
            paragraph.paragraph_format.line_spacing = Pt(1)
            paragraph.paragraph_format.page_break_before = True
            desired = body_columns
        elif paragraph.style.name in ('Wide Table Caption', 'Comparison Caption', 'Wide Figure'):
            desired = 1
        elif paragraph.style.name not in ('Caption', 'Table Note'):
            desired = body_columns
        if desired == current:
            continue
        section = document.add_section(WD_SECTION.NEW_PAGE if paragraph.style.name == 'Comparison Caption'
                                       else WD_SECTION.CONTINUOUS)
        marker = document.paragraphs[-1]
        marker.paragraph_format.line_spacing = Pt(1)
        marker.paragraph_format.space_after = Pt(0)
        paragraph._p.addprevious(marker._p)
        page(section, desired)
        current = desired


def format_table(table, layout):
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    table.autofit = False
    count = len(table.columns)
    width = TEXT_WIDTH if layout.wide else COLUMN_WIDTH
    weights = layout.widths or (1,) * count
    if not layout.widths and count <= 5:
        weights = (1.65,) + weights[1:]
    if count in (21, 22) and layout.wide:  # Common-platform comparison table.
        weights = (.37, .65, .47, .52, .47, .43) + (.40, .52, .40, .40) * 2 + (1.28,) + (.52,) * 4
        if count == 22:
            weights += (.69,)  # Equal-weight floor average.
        weights += (.81, .62)
    if len(weights) < count:
        remaining = count - len(weights)
        weights = (max(0.05, 1 - sum(weights)) / remaining,) * remaining + weights
    if len(weights) != count:
        raise ValueError('Word table column count differs from its LaTeX definition.')
    widths = [width * part / sum(weights) for part in weights]
    for column, column_width in zip(table.columns, widths):
        column.width = Pt(column_width)
    spans = []
    for i, row in enumerate(table.rows):
        for j, cell in enumerate(row.cells):
            marker = re.match(r'WORDROWSPAN(\d+)\s*', cell.text)
            if marker:
                # Replace only the marker; retain bold, math, and other cell runs.
                first_run = cell.paragraphs[0].runs[0]
                first_run.text = re.sub(r'^WORDROWSPAN\d+ ?', '', first_run.text)
                if first_run.text == '' and len(cell.paragraphs[0].runs) > 1:
                    next_run = cell.paragraphs[0].runs[1]
                    next_run.text = next_run.text.lstrip()
                spans.append((i, j, int(marker[1])))
    for i, j, span in spans:
        lower = table.cell(i + span - 1, j)
        if lower.text.strip():
            raise ValueError(f'Invalid source multirow at {i + 1}, {j + 1}.')
        table.cell(i, j).merge(lower)
    size = 6.5 if count > 12 else 8 if layout.wide else 7.8
    pr = table._tbl.tblPr
    table_width = pr.find(qn('w:tblW'))
    table_width.set(qn('w:w'), str(width * 20))
    table_width.set(qn('w:type'), 'dxa')
    for existing in pr.findall(qn('w:tblBorders')):
        pr.remove(existing)
    borders = add(pr, 'w:tblBorders')
    for side in ('top', 'bottom'):
        add(borders, 'w:' + side, [('w:val', 'single'), ('w:sz', 6), ('w:color', '000000')])
    for i, row in enumerate(table.rows):
        props = row._tr.get_or_add_trPr()
        add(props, 'w:cantSplit')
        if i < layout.header_rows:
            add(props, 'w:tblHeader')
        seen = set()
        group_start = count > 12 and any(start == i and column == 0 for start, column, _ in spans)
        for j, cell in enumerate(row.cells):
            if cell._tc in seen:
                continue
            seen.add(cell._tc)
            cell.width = Pt(sum(widths[j:j + cell._tc.grid_span]))
            cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
            props = cell._tc.get_or_add_tcPr()
            margins = add(props, 'w:tcMar')
            for side in ('left', 'right', 'top', 'bottom'):
                add(margins, 'w:' + side, [('w:w', 12 if count > 12 else 35), ('w:type', 'dxa')])
            if i == layout.header_rows - 1 or group_start:
                rule = add(props, 'w:tcBorders')
                side = 'w:top' if group_start else 'w:bottom'
                add(rule, side, [('w:val', 'single'), ('w:sz', 4), ('w:color', '000000')])
            for paragraph in cell.paragraphs:
                fmt = paragraph.paragraph_format
                fmt.space_before = fmt.space_after = Pt(1)
                fmt.first_line_indent = Pt(0)
                fmt.line_spacing = 1.02
                fmt.keep_with_next = layout.keep_with_figure or i < layout.header_rows or ((count > 12 or layout.keep_together) and i < len(table.rows) - 1)
                if j in layout.left_aligned_columns:
                    fmt.alignment = WD_ALIGN_PARAGRAPH.LEFT
                    contents = [child for child in paragraph._p if child.tag != qn('w:pPr')]
                    if len(contents) == 1 and contents[0].tag == qn('m:oMath'):
                        # Word may center an isolated equation independently of paragraph alignment.
                        equation = contents[0]
                        math_paragraph = OxmlElement('m:oMathPara')
                        add(add(math_paragraph, 'm:oMathParaPr'), 'm:jc', [('m:val', 'left')])
                        equation.addprevious(math_paragraph)
                        math_paragraph.append(equation)
                elif count > 5 or layout.widths == ():
                    fmt.alignment = WD_ALIGN_PARAGRAPH.CENTER if j > 0 or count > 5 else WD_ALIGN_PARAGRAPH.LEFT
                for run in paragraph.runs:
                    run.font.size = Pt(size)
                for run in paragraph._p.iter(qn('m:r')):
                    properties = run.find(qn('w:rPr'))
                    if properties is None:
                        properties = run.makeelement(qn('w:rPr'))
                        run.insert(1 if run.find(qn('m:rPr')) is not None else 0, properties)
                    add(properties, 'w:sz', [('w:val', round(size * 2))])


def normalize_math(document):
    # Explicit absolute-value bars avoid renderer substitutions. Empty equation
    # alignment cells should contain an invisible space, not a Word placeholder.
    for delimiter in list(document._element.iter(qn('m:d'))):
        properties = delimiter.find(qn('m:dPr'))
        argument = delimiter.findall(qn('m:e'))
        if properties is None or len(argument) != 1:
            continue
        bars = [properties.find(qn('m:' + side)) for side in ('begChr', 'endChr')]
        if not all(bar is not None and bar.get(qn('m:val')) == '|' for bar in bars):
            continue
        bar = OxmlElement('m:r')
        add(add(bar, 'm:rPr'), 'm:sty', [('m:val', 'p')])
        add(bar, 'm:t').text = '|'
        delimiter.addprevious(bar)
        for child in list(argument[0]):
            delimiter.addprevious(child)
        delimiter.addprevious(deepcopy(bar))
        delimiter.getparent().remove(delimiter)
    for row in document._element.iter(qn('m:mr')):
        for cell in row.findall(qn('m:e')):
            if len(cell) == 0:
                add(add(cell, 'm:r'), 'm:t').text = '\u00a0'


def format_experiment_spacing(document, section_number):
    # Pandoc's Body Text style supplies a 9 pt paragraph gap. The PDF's
    # experiment pages use normal paragraph indentation, with no extra gap.
    in_experiments = False
    for paragraph in document.paragraphs:
        if paragraph.style.style_id == 'Heading1':
            in_experiments = paragraph.text.startswith(f'{section_number}. ')
        if not in_experiments:
            continue
        fmt = paragraph.paragraph_format
        if paragraph.style.name in ('First Paragraph', 'Body Text'):
            fmt.line_spacing = Pt(12.5)
            fmt.space_before = fmt.space_after = Pt(0)
        elif paragraph.style.name == 'Equation':
            fmt.space_before = fmt.space_after = Pt(3)


def position_opening_figure(document, references):
    """Keep the opening image and its editable caption beside the abstract.

    Identical paragraph-frame properties group the two paragraphs in one
    floating frame. Body prose can continue down the first column and below
    the frame, rather than leaving a column half-empty for an inline image.
    """
    number = references.get('fig:opening_overview')
    if number is None:
        return
    paragraphs = document.paragraphs
    caption_index = next(i for i, p in enumerate(paragraphs)
                         if p.text.startswith(f'图 {number}．'))
    caption = paragraphs[caption_index]
    picture = paragraphs[caption_index - 1]
    if not list(picture._p.iter(qn('w:drawing'))):
        raise ValueError('The opening caption must follow its figure image.')
    for paragraph in (picture, caption):
        properties = paragraph._p.get_or_add_pPr()
        frame = OxmlElement('w:framePr')
        for key, value in {
            'w': round(COLUMN_WIDTH * 20), 'x': 6240, 'y': 3300,
            'hAnchor': 'page', 'vAnchor': 'page', 'wrap': 'around',
            'hSpace': 120, 'vSpace': 80,
        }.items():
            frame.set(qn('w:' + key), str(value))
        properties.append(frame)
        paragraph.paragraph_format.left_indent = Pt(0)
        paragraph.paragraph_format.right_indent = Pt(0)
        paragraph.paragraph_format.first_line_indent = Pt(0)
    picture.paragraph_format.space_before = Pt(0)
    picture.paragraph_format.space_after = Pt(5)
    caption.paragraph_format.space_before = Pt(0)
    caption.paragraph_format.keep_with_next = False


def export_word(root, aux_file, work):
    aux = aux_file.read_text()
    references = {key: strip_mbox(value) for key, value in re.findall(r'\\newlabel\{([^{}]+)\}\{\{('+NUMBER+r')\}', aux)}
    headings = [strip_mbox(value) for value in re.findall(r'\\@writefile\{toc\}.*?\\numberline \{('+NUMBER+r')\}', aux)]
    citations = dict(re.findall(r'\\bibcite\{([^{}]+)\}\{(\d+)\}', aux))
    source, layouts, running_head = latex_for_word(root, work, references, citations)
    original = work / 'manuscript.tex'
    original.write_text(source)
    parsed = subprocess.check_output(['pandoc', '-f', 'latex', '-t', 'json', str(original)], cwd=work)
    tree = json.loads(parsed)
    float_pages = {key: int(page) for key, page in re.findall(
        r'\\newlabel\{((?:fig|tab):[^{}]+)\}\{\{[^{}]+\}\{(\d+)\}', aux)}
    paired_figures = group_method_figures(tree['blocks'], float_pages)
    arrange_experiment_floats(tree['blocks'], float_pages)
    for label in ('tab:notation', 'tab:observer_failure_policy',
                  'tab:experiment_time_distance'):
        if label in layouts:
            layouts[label].keep_together = True
    if ('tab:benchmark_scenes' in layouts and 'tab:benchmark_scenes' in float_pages and
            float_pages['tab:benchmark_scenes'] == float_pages.get('fig:benchmark_scene_layouts')):
        layouts['tab:benchmark_scenes'].keep_with_figure = True
    tables, equations = word_blocks(tree, layouts, references, headings, work)
    ast = work / 'manuscript.json'
    ast.write_text(json.dumps(tree, ensure_ascii=False))
    output = work / 'manuscript.docx'
    converted = subprocess.run(['pandoc', '-f', 'json', '-t', 'docx', str(ast), '-o', str(output)],
                               cwd=work, check=True, text=True, stderr=subprocess.PIPE)
    if 'Could not convert TeX math' in converted.stderr:
        raise ValueError(converted.stderr)
    document = Document(output)
    typography(document, running_head)
    format_experiment_spacing(document, references.get('sec:experiments'))
    for paragraph in document.paragraphs:
        if any(paragraph.text.startswith(f'图 {references[label]}．') for label in paired_figures):
            paragraph.paragraph_format.keep_with_next = True
    set_sections(document)
    position_opening_figure(document, references)
    paragraphs = {paragraph._p: paragraph for paragraph in document.paragraphs}
    for table, layout in zip(document.tables, tables, strict=True):
        format_table(table, layout)
        if layout.keep_with_figure:
            note = paragraphs.get(table._tbl.getnext())
            if note is not None and note.style.name == 'Table Note':
                note.paragraph_format.keep_with_next = True
    normalize_math(document)
    body = document._element.body
    assert len(list(body.iter(qn('w:drawing')))) == sum(1 for label in layouts if label.startswith('fig:'))
    assert len(list(body.iter(qn('m:oMathPara')))) >= equations
    assert sum(p.style.name == 'Bibliography' for p in document.paragraphs) == len(citations)
    document.save(work / '论文中文初稿.docx')
    print(f'Word 已生成，{len(tables)} 张可编辑表格，{equations} 个编号公式。', flush=True)
