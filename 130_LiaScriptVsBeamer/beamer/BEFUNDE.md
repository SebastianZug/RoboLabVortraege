# Befunde der Beamer-Demos

Gebaut am 15.12.2026 mit `texlive/texlive:latest` (TeX Live 2026), LuaLaTeX, Vorlage TUBAF-LaTeX v3.2.0 (`tubaf/`, MIT-Lizenz). Aufruf: `./build.sh [name]`.

## Build

| Datei           | Ergebnis | Bemerkung |
| --------------- | -------- | --------- |
| `01_basis`      | ✅ baut   | 9 Seiten (3 Folien, Overlays als Zusatzseiten) |
| `02_animate`    | ✅ baut   | 960 KB (30 eingebettete PNG-Frames) |
| `03_video`      | ✅ baut   | `media9nf`, MP4 eingebettet |
| `04_quiz`       | ⚠️ baut erst mit Zusatz-Repository | Mit Standard-TeX-Live: ``! LaTeX Error: File `exerquiz.sty' not found.`` – AcroTeX liegt nicht in TeX Live, sondern im Repository `tlcontrib`. Gebaut mit `IMAGE=texlive-acrotex ./build.sh 04_quiz` (siehe `Dockerfile.acrotex`). |
| `05_tagged`     | ❌ baut nicht | `! Class beamer Error: The beamer class is not compatible with \DocumentMetadata` |
| `06_ltxtalk`    | ✅ baut   | `ltx-talk` 0.6.16 (2026-12-08), benötigt LaTeX ≥ 2026-06-01; `tubaf-beamer` ist nicht nutzbar, nur `tubaf-fonts` |

## Tagging

| Datei             | `pdfinfo` Tagged | PDF-Version |
| ----------------- | ---------------- | ----------- |
| `01_basis.pdf`    | no               | 1.7         |
| `05_tagged.pdf`   | – (Build-Abbruch, s. o.) | –   |
| `06_ltxtalk.pdf`  | yes              | 2.0         |

## Viewer-Tests

✅ funktioniert · ⚠️ eingeschränkt · ❌ nicht · ? noch nicht getestet

| Datei             | Okular | Evince | Firefox 162 (pdf.js) | Chrome | Acrobat (VM) | Handy |
| ----------------- | :----: | :----: | :------------------: | :----: | :----------: | :---: |
| `01_basis.pdf`    | ✅ (Handtest) |   ?    | ✅ Overlays als Seiten | ✅ Overlays als Seiten (Chromium/Playwright) | ✅ (Handtest) |   ?   |
| `02_animate.pdf`  | ❌ spielt nicht ab (Handtest) |   ?    | ✅ spielt ab (Handtest) | ❌ spielt nicht ab (Handtest) | ✅ spielt ab (Handtest) | ? |
| `03_video.pdf`    | ✅ spielt ab (Handtest) |   ?    | ✅ spielt ab, Platzhaltertext bleibt im Hintergrund sichtbar (Handtest) | ❌ nur Platzhalter, kein RichMedia (Chromium/Playwright) | ❌ Videofläche bleibt schwarz trotz Vertrauensfreigabe, auch ohne `../` im Asset-Namen; dieselbe MP4 läuft im Windows-Mediaplayer der VM (Handtest) | ? |
| `04_quiz.pdf`     | ❌ funktioniert nicht (Handtest) |   ?    | ⚠️ Auswertung funktioniert, Schaltflächen (Begin/End Quiz, Correct) unsichtbar (Handtest) | ✅ Schaltflächen sichtbar, Auswertung „Score: 1 out of 1“ (Chromium/Playwright) | ✅ inkl. Schaltflächen (Handtest) | ? |
| `06_ltxtalk.pdf`  |   ?    |   ?    |          ?           | ✅ 6 Seiten, Overlays als Seiten (Chromium/Playwright) |      ?       |   ?   |

Getestete Versionen: Okular 23.08.5 (Ubuntu-Paket), Firefox 162, Chromium (Playwright, eingebauter PDF-Viewer wie in Chrome), Acrobat Reader in einer Windows-VM. „headless“: gerendert mit `firefox --headless --screenshot`, ohne Interaktion. „Handtest“: vom Vortragenden geprüft. Alle übrigen Zellen sind Handtests für den Vortragenden; danach `presentation.md`, Kapitel „Zwischenstand: Die Viewer-Matrix“ nachziehen.
