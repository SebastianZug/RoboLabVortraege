#!/usr/bin/env bash
# Baut beamer/<name>.tex mit aktuellem TeX Live im Docker-Container.
# Aufruf: ./build.sh [name ...]   (ohne Argument: alle *.tex)
set -euo pipefail
cd "$(dirname "$0")"

IMAGE=${IMAGE:-texlive/texlive:latest}
names=("$@")
if [ ${#names[@]} -eq 0 ]; then
  names=()
  for f in *.tex; do names+=("${f%.tex}"); done
fi

status=0
for n in "${names[@]}"; do
  echo "== $n"
  if docker run --rm -u "$(id -u):$(id -g)" -e HOME=/tmp \
      -v "$PWD/..":/w -w /w/beamer -e TEXINPUTS=./tubaf//: \
      "$IMAGE" latexmk -lualatex -interaction=nonstopmode -halt-on-error "$n.tex" > "$n.buildlog" 2>&1; then
    echo "   ok"
  else
    echo "   FEHLER (siehe $n.buildlog)"
    status=1
  fi
  docker run --rm -u "$(id -u):$(id -g)" -e HOME=/tmp -v "$PWD/..":/w -w /w/beamer \
    "$IMAGE" latexmk -c "$n.tex" > /dev/null 2>&1 || true
done
exit $status
