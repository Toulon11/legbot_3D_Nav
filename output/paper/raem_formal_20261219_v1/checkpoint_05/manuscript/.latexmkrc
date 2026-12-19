# Project-local Unicode engine configuration.
$pdf_mode = 5;
$xelatex = 'xelatex -no-shell-escape %O %S';
# Also covers a caller explicitly requesting latexmk -pdf.
$pdflatex = $xelatex;
# Reuse installed TeX Live formats in preview environments with isolated HOME.
if (-f '/var/lib/texmf/web2c/xetex/xelatex.fmt') {
    $ENV{'TEXFORMATS'} = '/var/lib/texmf/web2c//:';
    $ENV{'TEXMFSYSVAR'} = '/var/lib/texmf';
    $ENV{'TEXMFCNF'} = '/etc/texmf/web2c:/usr/share/texlive/texmf-dist/web2c:';
}
