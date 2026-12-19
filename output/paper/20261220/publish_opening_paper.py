#!/usr/bin/env python3
"""Install the checked opening-figure change in the user's desktop manuscript."""
from pathlib import Path
import hashlib
import json
import shutil
import subprocess

ROOT = Path('/home/likai/legbot_3D_Nav/output/paper/20261220')
STAGE = ROOT / 'manuscript_opening_v1'
TARGET = Path('/home/likai/Desktop/论文撰写/中文初稿')
BACKUP = ROOT / 'manuscript_opening_before'
FILES = [
    'main.tex', 'export_word.py', 'sections/introduction.tex',
    'sections/opening_figure.tex', 'figures/opening_overview.pdf',
    'figures/opening_overview.png', '开篇概览图更新说明.md',
]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    expected = json.loads((STAGE / 'opening_before_hashes.json').read_text())
    for name, value in expected.items():
        if digest(TARGET / name) != value:
            raise RuntimeError(f'Desktop source changed since review: {name}')
    BACKUP.mkdir(exist_ok=True)
    for name in FILES + ['main.pdf', '论文中文初稿.docx']:
        current = TARGET / name
        if current.is_file():
            saved = BACKUP / name
            if saved.exists():
                raise RuntimeError(f'Backup already exists: {saved}')
            saved.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(current, saved)
    for name in FILES:
        target = TARGET / name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(STAGE / name, target)
    with Path('/tmp/paper_opening_desktop_make.log').open('w') as log:
        subprocess.run(['make'], cwd=TARGET, stdout=log, stderr=subprocess.STDOUT, check=True)
    report = dict(target=str(TARGET), backup=str(BACKUP),
                  installed_files={name: digest(TARGET/name) for name in FILES},
                  outputs={name: digest(TARGET/name) for name in ['main.pdf', '论文中文初稿.docx']})
    (ROOT / 'opening_paper_publication.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print('Updated desktop manuscript with make:', TARGET)


if __name__ == '__main__':
    main()
