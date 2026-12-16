# LiaScript vs. Beamer – Vortrag Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 45-min-Bits&Bytes-Vortrag `130_LiaScriptVsBeamer/presentation.md` plus kompilierte Beamer-Demos (TUBAF-Vorlage), KI-Vergleich und Viewer-Matrix, bis Do 17.12.2026.

**Architecture:** Ein durchlaufendes Beispiel (PID-Regler, Sprungantwort) existiert zweimal: als `tubaf-beamer`-Demos (eine `.tex` je Feature, gebaut per Docker mit aktuellem TeX Live) und als LiaScript-Folien im Vortrag selbst. Gemeinsame Assets (Video, Plot-Daten) werden einmal per Python erzeugt und von beiden Seiten genutzt.

**Tech Stack:** LiaScript (CodeRunner-Import, Klassenraum-Umfragen), Docker `texlive/texlive:latest` (lualatex, latexmk), TUBAF-LaTeX v3.2.0 (MIT), Python 3 + matplotlib + ffmpeg, qrencode, pdfinfo/pdftotext, liascript-devserver, Playwright.

**Spec:** `docs/superpowers/specs/2026-12-15-liascript-vs-beamer-design.md`

## Global Constraints

- Sprache Deutsch; Header/Titelblock nach Muster `91_AICoding/presentation.md` (TUBAF-Icon, `narrator: Deutsch Female`, `import` CodeRunner, Badge-Link auf `.../main/130_LiaScriptVsBeamer/presentation.md#1`), Titelzeile „Donnerstag, 17.12.2026, 17 Uhr, RoboLab der TU Bergakademie Freiberg“.
- Beamer-Demos nutzen ausschließlich `\documentclass{tubaf-beamer}` + `\usepackage[sans]{tubaf-fonts}` (außer der `ltx-talk`-Demo).
- Jede Aussage zum Stand von Beamer/LaTeX trägt im Vortrag einen Quellenlink.
- Viewer-Matrix-Einträge nur aus echten Tests; ungetestete Zellen bleiben „?“.
- Fairness-Inventar des Specs muss vollständig im Vortrag auftauchen.
- Sparsame Kommentare in Code-Blöcken.
- Kein Commit ohne Freigabe des Vortragenden; Push macht der Vortragende.

## Review Focus

1. **Beamer schlecht vorgeführt:** Jede Beamer-Demo muss im besten Viewer tatsächlich funktionieren – Task 3 dokumentiert pro PDF den Acrobat-Test (durch den Vortragenden in der VM).
2. **Kein WLAN / Klassenraum fällt aus:** Jede Umfrage muss ohne Klassenraum lokal funktionieren und auf der Folie einen Hinweis „Handzeichen“ haben – Task 5 prüft das.
3. **Kurs lädt im Hörsaal nicht (CDN, Import):** Vortrag muss ohne CodeRunner-Server sinnvoll bleiben (ausführbarer Code ist Bonus) – Task 5 prüft Render ohne Ausführung.
4. **Handy-Ansicht:** Teilnehmende öffnen den Kurs auf dem Smartphone – Task 5 prüft Rendering bei 390×844.
5. **Video nicht abspielbar:** MP4 muss H.264/yuv420p sein (Browser + RichMedia) – Task 2 prüft per `ffprobe`.

---

### Task 1: Build-Umgebung für TUBAF-Beamer

**Files:**
- Create: `130_LiaScriptVsBeamer/beamer/tubaf/` (Inhalt von `~/Downloads/tubaf-3.2.0.zip:tubaf/*.sty|*.cls|LICENSE`, ohne `doc/`, `examples/`)
- Create: `130_LiaScriptVsBeamer/beamer/build.sh`

**Interfaces:**
- Produces: `beamer/build.sh <name>` baut `beamer/<name>.tex` → `beamer/<name>.pdf` im Container mit `TEXINPUTS=./tubaf//:`; ohne Argument alle `*.tex`. Exit ≠ 0 bei Fehler.

- [ ] **Step 1:** `docker pull texlive/texlive:latest`; Erwartung: Image vorhanden (`docker images texlive/texlive`).
- [ ] **Step 2:** Klassendateien + LICENSE nach `beamer/tubaf/` kopieren.
- [ ] **Step 3:** `build.sh` schreiben: `docker run --rm -u $(id -u):$(id -g) -v "$PWD":/w -w /w -e TEXINPUTS=./tubaf//: texlive/texlive:latest latexmk -lualatex -interaction=nonstopmode -halt-on-error <name>.tex`; Hilfsdateien danach mit `latexmk -c` entfernen.
- [ ] **Step 4:** Rauchtest mit `beamer/smoke.tex` (Minimaldokument aus der Brainstorming-Session: Titel + eine Folie mit `\item<2->` und PID-Formel). Run: `./build.sh smoke && pdfinfo smoke.pdf | grep Pages` → Expected: `Pages: 3`. Danach `smoke.*` löschen.

### Task 2: Gemeinsame Assets (PID-Sprungantwort)

**Files:**
- Create: `130_LiaScriptVsBeamer/assets/make_assets.py`
- Create (generiert): `assets/pid_step.mp4`, `assets/frames/step_###.png`, `assets/pid_step.csv`

**Interfaces:**
- Produces: `pid_step.csv` (Spalten `t,y_p,y_pi,y_pid`, PT2-Strecke, t=0…10 s, 0,05 s Raster); `frames/step_000.png…step_NNN.png` (≤ 40 Frames, für `animate`); `pid_step.mp4` (H.264, yuv420p, ≤ 10 s, ≤ 2 MB).

- [ ] **Step 1:** `make_assets.py` schreiben (Simulation mit Euler-Integration, Parameter frei wählbar, so dass P bleibende Regelabweichung, PI Überschwingen, PID gute Antwort zeigt).
- [ ] **Step 2:** Run: `python3 make_assets.py && ffprobe -v error -show_entries stream=codec_name,pix_fmt assets/pid_step.mp4` → Expected: `codec_name=h264`, `pix_fmt=yuv420p`; `ls assets/frames | wc -l` ≤ 40; `du -k assets/pid_step.mp4` ≤ 2048.

### Task 3: Beamer-Demos + Tagging-Befund

**Files:**
- Create in `130_LiaScriptVsBeamer/beamer/`: `01_basis.tex` (Titel, Overlays `\pause`/`\item<2->`, PID-Formel, pgfplots aus `../assets/pid_step.csv`), `02_animate.tex` (`\animategraphics` über `../assets/frames/step_`), `03_video.tex` (`media9nf`, `../assets/pid_step.mp4`), `04_quiz.tex` (`exerquiz`: 2 Fragen zum PID-Verhalten, JavaScript-Auswertung), `05_tagged.tex` (`\DocumentMetadata{lang=de,pdfstandard=ua-2,tagging=on}` vor `tubaf-beamer`), `06_ltxtalk.tex` (`ltx-talk`, gleicher Inhalt wie 01, getaggt)
- Create: `beamer/BEFUNDE.md`

**Interfaces:**
- Consumes: `build.sh` (Task 1), Assets (Task 2)
- Produces: `beamer/0N_*.pdf`; `BEFUNDE.md` mit Abschnitten `## Build` (welche Datei baut, welche Warnungen/Fehler wörtlich) und `## Tagging` (Ergebnis von `pdfinfo` „Tagged:“ für 01, 05, 06).

- [ ] **Step 1:** `01_basis.tex` schreiben; Run: `./build.sh 01_basis && pdftotext 01_basis.pdf - | grep -c "K_p\|PID"` → ≥ 1; `pdfinfo` Pages > Anzahl Frames (Overlays erzeugen Zusatzseiten).
- [ ] **Step 2:** 02–04 schreiben und bauen; Erwartung: alle drei PDFs entstehen. Scheitert ein Paket, Fehlermeldung wörtlich in `BEFUNDE.md` – kein Workaround, der Befund ist Vortragsinhalt.
- [ ] **Step 3:** 05 und 06 bauen; `pdfinfo 0{1,5,6}_*.pdf | grep Tagged` in `BEFUNDE.md` übernehmen. Erwartung (zu verifizieren, nicht zu erzwingen): 01 `no`, 05 Fehler oder Warnung „beamer not supported“, 06 `yes`.
- [ ] **Step 4:** Rendering-Kontrolle: `pdftoppm -png -r 50 -f 1 -l 3 01_basis.pdf /tmp/.../check` und Bilder ansehen (TUBAF-Layout, kein Overfull-Abschnitt).
- [ ] **Step 5:** Checkliste für den Vortragenden in `BEFUNDE.md` (`## Viewer-Tests`): Tabelle Datei × {Okular, Evince, Firefox, Acrobat (VM), Handy} mit „?“; Firefox-Spalte selbst per Playwright (`file://`-URL, Screenshot nach 3 s) füllen.

### Task 4: KI-Generierbarkeit

**Files:**
- Create: `130_LiaScriptVsBeamer/ki/prompt.md`, `ki/beamer_roh.tex`, `ki/liascript_roh.md`, `ki/liascript_mit_skill.md`, `ki/AUSWERTUNG.md`

**Interfaces:**
- Produces: `AUSWERTUNG.md` mit je Variante: kompiliert/rendert (ja/nein + Fehlermeldung wörtlich), Anzahl nötiger Korrekturen, auffällige Fehler. Wird in Task 5 als Tabelle zitiert.

- [ ] **Step 1:** `prompt.md`: ein identischer Prompt („Erstelle 3 Folien zum PID-Regler für Erstsemester mit Formel, schrittweisem Aufdecken und einer Verständnisfrage“), nur Zielformat wechselt.
- [ ] **Step 2:** Je ein frischer Subagent ohne Projektkontext und ohne LiaScript-Skill erzeugt `beamer_roh.tex` und `liascript_roh.md`; ein dritter mit `liascript-syntax`-Skill erzeugt `liascript_mit_skill.md`. Ausgaben unverändert speichern, Modellname in `AUSWERTUNG.md`.
- [ ] **Step 3:** `beamer_roh.tex` nach `beamer/` kopieren, mit `build.sh` bauen (Standard-`beamer`-Klasse falls so generiert); LiaScript-Varianten im devserver öffnen (Playwright-Screenshot). Ergebnisse in `AUSWERTUNG.md`.

### Task 5: Vortrag `presentation.md`

**Files:**
- Create: `130_LiaScriptVsBeamer/presentation.md`
- Create: `130_LiaScriptVsBeamer/images/qr_kurs.png` (`qrencode -s 10 -o images/qr_kurs.png "<Kurs-URL>"`)

**Interfaces:**
- Consumes: `beamer/*.pdf`, `beamer/BEFUNDE.md`, `assets/*`, `ki/AUSWERTUNG.md`

Kapitel (Zeiten aus dem Spec): `## 1. Einstieg` (QR-Code, Umfrage „Womit erstellen Sie Ihre Folien?“, Hinweis Klassenraum + Handzeichen) · `## 2. Zwei Philosophien` (Beamer-Quelltext von 01_basis neben LiaScript-Markdown derselben Folie; Pipeline-Skizze als `ascii`-Diagramm .tex→PDF vs. .md→Browser) · `## 3. Was geht heute?` (Unterkapitel Overlays, Animation, Video, Quiz, Barrierefreiheit; jeweils Beamer-Quelltextauszug + Link aufs PDF, dann LiaScript-Gegenstück live auf der Folie: `{{1}}`, Chart/Animation aus `pid_step.csv`, `!?[](assets/pid_step.mp4)`, LiaScript-Quiz, TTS-Kommentar; Viewer-Matrix aus `BEFUNDE.md`; Erklärung „getaggtes PDF“ mit Baum-Skizze) · `## 4. KI-Generierbarkeit` (Prompt, Ergebnis-Tabelle aus `AUSWERTUNG.md`, KI als Leser) · `## 5. Lehrsituationen` (5 Situationen, je neutrale Pro/Contra + Umfrage, danach Einschätzung des Vortragenden per `{{1}}`) · `## 6. Fazit` (Abschlussumfrage, Matrix „wann was“, Schwächen beider Seiten laut Fairness-Inventar, Quellenliste) · optional ausführbarer Python-Block (CodeRunner) zur Sprungantwort.

- [ ] **Step 1:** Datei schreiben (liascript-syntax-Skill für Umfrage-/Quiz-/Effekt-Syntax laden).
- [ ] **Step 2:** Run: `liascript-devserver --input presentation.md` + Playwright: alle Kapitel öffnen, Konsole ohne Fehler, Screenshot je Kapitel; Viewport 390×844 für Kapitel 1 und 5.
- [ ] **Step 3:** Fairness-Check: jede Zeile des Fairness-Inventars im Spec per `grep` im Vortrag auffindbar; jede Beamer-Aussage in Kap. 3 hat Link.
- [ ] **Step 4:** Zeitprobe: Wortzahl je Kapitel gegen Zeitbudget (≈ 110 Wörter/min gesprochener Text inkl. Kommentare) – Abweichung > 30 % im Kapitel kürzen.

### Task 6: README-Eintrag und Übergabe

**Files:**
- Modify: `README.md` (neue erste Tabellenzeile, Datum 17.12.2026, Titel „LiaScript vs. Beamer – Folien für die Lehre im Vergleich“, Link nach Muster der anderen Zeilen)

- [ ] **Step 1:** Zeile einfügen, Link-URL identisch mit Badge in `presentation.md`.
- [ ] **Step 2:** Zusammenfassung für den Vortragenden: offene Viewer-Tests (Okular, Evince, Acrobat-VM, Handy), Bildschirmaufnahmen der Acrobat-Demos, Klassenraum anlegen, Push. Commit erst nach Freigabe:

```bash
git add 130_LiaScriptVsBeamer README.md docs/superpowers
git commit -m "Add LiaScript vs. Beamer talk"
```
