#!/usr/bin/env python3
"""Compile the Chinese IEEE manuscript to PDF and editable Word."""
import fcntl
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

from export_word import export_word


def main():
    root = Path(__file__).resolve().parent
    for command in ('latexmk', 'xelatex', 'pandoc', 'pdftoppm'):
        if shutil.which(command) is None:
            sys.exit(f'Missing paper build dependency: {command}')
    build = root / '.paper-build'
    build.mkdir(exist_ok=True)
    # Keep latexmk's dependency database and compile serially in this directory.
    with (build / 'build.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        subprocess.run([
            'latexmk', '-xelatex', '-interaction=nonstopmode', '-halt-on-error',
            '-outdir=.paper-build', 'main.tex',
        ], cwd=root, check=True)
        log = (build / 'main.log').read_text(errors='replace')
        if any(problem in log for problem in (
            'There were undefined references', 'There were undefined citations', 'Missing character:',
        )):
            sys.exit('LaTeX has unresolved references or missing characters. See .paper-build/main.log.')
        with TemporaryDirectory(prefix='formats-', dir=build) as scratch:
            work = Path(scratch)
            export_word(root, build / 'main.aux', work)
            shutil.copyfile(build / 'main.pdf', work / 'main.pdf')
            # Both formats have been built before touching either published file.
            for name in ('论文中文初稿.docx', 'main.pdf'):
                os.chmod(work / name, 0o644)
                os.replace(work / name, root / name)
    print(f'已更新 {root / "main.pdf"} 和 {root / "论文中文初稿.docx"}')


if __name__ == '__main__':
    main()
