#!/bin/sh
# Build the paper and the arXiv source zip. Run from paper/.
set -e
pdflatex -interaction=nonstopmode main.tex >/dev/null
bibtex main >/dev/null
pdflatex -interaction=nonstopmode main.tex >/dev/null
pdflatex -interaction=nonstopmode main.tex >/dev/null
rm -f arxiv.zip
zip -q -X arxiv.zip main.tex main.bbl references.bib numbers.tex tab_grippers.tex tab_tasks.tex figures/*.pdf
