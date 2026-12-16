# Design: Bits&Bytes-Vortrag „LiaScript vs. Beamer in der Lehre“

Stand: 2026-12-15 · Vortrag: Donnerstag, 17.12.2026, 17 Uhr, RoboLab TUBAF · Dauer: 45 min

## Absicht

Lehrende der TU Bergakademie sollen nach dem Vortrag eine **begründete Antwort auf „Welches Werkzeug für welche Lehrsituation?“** haben – kein Umstiegs-Plädoyer. Der Vortragende ist Mitentwickler von LiaScript; **Fairness ist deshalb das zentrale Qualitätskriterium**. Beamer muss erkennbar Runden gewinnen.

## Publikum

- Vor allem Lehrende der TUBAF, **ohne vorausgesetzte Kenntnisse** in LaTeX/Beamer oder LiaScript.
- Einige Vertreter:innen der TUBAF-LaTeX-Gruppe (kennen Beamer sehr gut, werden auf Fairness und Aktualität achten).
- Einige Studierende (Perspektive der Lernenden).

## Ziele / Nicht-Ziele / Anti-Ziele

- **Ziele:** Beide Werkzeuge niedrigschwellig einführen; den *aktuellen* Stand von Beamer bei Animation, Video, Interaktivität, Barrierefreiheit ehrlich zeigen; KI-Generierbarkeit als neue Dimension aufnehmen; am Ende eine gemeinsam erarbeitete Matrix „wann was“.
- **Nicht-Ziele:** LaTeX- oder LiaScript-Tutorial; vollständige Feature-Liste; Word/PowerPoint-Vergleich (nur am Rand als Kontrast).
- **Anti-Ziele:** Beamer wird mit veraltetem Wissen oder schlechtem Beispiel vorgeführt; der Vortrag wirkt wie Werbung; Live-Demos scheitern an fehlenden Paketen.

## Gewählter Ansatz

**Lehrsituationen als roter Faden + ein durchlaufendes Beispiel (PID-Regler mit Sprungantwort)**, das in beiden Welten umgesetzt wird.

Verworfen:
- *Reiner Kriterienkatalog* (wie im Word/LaTeX-Vortrag): Kriterienauswahl wirkt parteiisch, trocken für LaTeX-Kenner.
- *Nur „ein Inhalt, zwei Umsetzungen“*: Vergleichskriterien ergeben sich zufällig aus dem Beispiel.

## Ablauf (45 min)

| Min.  | Block                      | Inhalt |
| ----- | -------------------------- | ------ |
| 0–4   | Einstieg                   | LiaScript-Umfrage „Womit erstellen Sie Ihre Folien?“ |
| 4–11  | Zwei Philosophien          | PID-Ausschnitt als Beamer-Quelltext → PDF und als LiaScript-Markdown → Browser. Gleich gewichtete Kurzeinführung, kein Vorwissen nötig. |
| 11–22 | Was geht heute?            | Je Feature Beamer zuerst, dann LiaScript: Overlays (`\pause`, `<2->` vs. `{{1}}`), Animation (`animate` vs. Animation/Chart), Video (`media9` → `media9nf` vs. `!?[]()`), Quiz (`exerquiz` vs. LiaScript-Quiz), Barrierefreiheit (Tagged PDF, Beamer nicht unterstützt → `ltx-talk` vs. HTML/TTS). Live wird eine **Viewer-Matrix** gefüllt (Acrobat / Okular / Evince / Firefox-pdf.js / Handy). |
| 22–30 | KI-Generierbarkeit         | Gleicher Prompt → Beamer- und LiaScript-Folie. Kriterien: Trainingsdatenlage (Beamer im Vorteil), Fehlerbild (Compile-Fehler/Overfull-Box unsichtbar für das Modell vs. „rendert trotzdem, evtl. falsch“), Hilfsmittel (LiaScript-Skills/`agent:`-Links), KI als *Leser* (Markdown/Text maschinenlesbar, PDF schwerer). |
| 30–38 | Lehrsituationen            | Hörsaal, Selbststudium/Skript, Übung mit Code, Druck & Prüfung, Fachvortrag/Konferenz – je kurze Einschätzung, wer gewinnt. |
| 38–45 | Fazit & Diskussion         | Abschlussumfrage, Matrix „wann was“, ehrliche Schwächen beider Seiten. |

### Fairness-Inventar (muss im Vortrag vorkommen)

- **Beamer stark:** Typografie & Mathe, Druck/PDF als stabiles Archivformat, Offline ohne Browser, Etabliertheit bei Konferenzen/Journals, große Community, KI kennt es sehr gut.
- **Beamer schwach:** Multimedia/Interaktivität hängt am Viewer; Beamer nicht taggbar (Barrierefreiheit), Nachfolger `ltx-talk` noch jung.
- **LiaScript stark:** Interaktivität (Quiz, Code, TTS) im Browser, OER-Nachnutzung, Git-freundlich, Export (SCORM/PDF/…).
- **LiaScript schwach:** weniger Layoutkontrolle, PDF-/Druckqualität, Abhängigkeit von Browser und CDN-Importen, kleinere Community, weniger Trainingsdaten für KI.

## Artefakte

- `130_LiaScriptVsBeamer/presentation.md` – Vortrag; Header/Titelblock nach Muster `91_AICoding` (TUBAF-Icon, `narrator`, `import` CodeRunner), nummerierte Kapitel.
- `130_LiaScriptVsBeamer/beamer/` – PID-Beispiel als `.tex` + kompiliertes PDF, eine Datei pro Feature-Demo (overlays, animate, video, quiz, tagged), damit jede Demo einzeln im Viewer geöffnet werden kann.
- `130_LiaScriptVsBeamer/ki/` – verwendeter Prompt und unbearbeitete KI-Ausgaben beider Formate (Transparenz).
- Eintrag in der Tabelle des Repo-`README.md`.

## Randbedingungen

- Lokal: TeX Live 2023 mit `beamer`, `animate`, `pgfplots`, `media9`; Okular und Evince vorhanden; **fehlend:** `media9nf`, `ltx-talk` (benötigt LaTeX ≥ Nov 2025), `exerquiz`, `pdfpc`.
- Aussagen zum Stand von Beamer müssen mit Quellen belegt sein (Links im Vortrag).
- Sparsame Kommentare in Code-Blöcken.

## Entscheidungen des Umsetzenden (vom Vortragenden zu prüfen)

- **Lehrsituationen:** Pro Situation neutrale Pro/Contra-Stichpunkte, dann Publikumsabstimmung; die Einschätzung des Vortragenden folgt erst danach (Fairness).
- **KI-Demo:** Ausgaben vorab erzeugt, kompiliert/gerendert und in `ki/` abgelegt; Live-Prompt nur optional als Zugabe.

## Vom Vortragenden entschieden

- **Umfragen live über den LiaScript-Klassenraum** – bewusst als Feature-Demo. Einstieg mit QR-Code/Kurzlink auf den Kurs (GitHub-Raw-URL über liascript.github.io), Klassenraum vorab anlegen. Plan B ohne WLAN: Handzeichen, Ergebnisse vom Vortragenden eingetragen.
- **Viewer-Matrix:** Okular, Evince, Firefox (pdf.js) unter Linux, Acrobat Reader in der lokalen Windows-VM (nur für „Beamer in Bestform“, v. a. `exerquiz`), Handy. Matrix-Einträge werden nach echten Tests befüllt, nicht aus der Doku übernommen. Acrobat-Demos zusätzlich als kurze Bildschirmaufnahme sichern.
- Voraussetzung: Kurs muss vor Donnerstag öffentlich auf GitHub liegen (Push durch den Vortragenden).

## Beamer-Vorlage (entschieden)

- Offizielle Klasse `tubaf-beamer` aus TUBAF-LaTeX v3.2.0 (`~/Downloads/tubaf-3.2.0.zip`, gepflegt von der TUBAF-LaTeX-Gruppe), mit `tubaf-fonts` (TeX Gyre). Klassendateien werden in `130_LiaScriptVsBeamer/beamer/` mitgeliefert bzw. per `TEXINPUTS` eingebunden (Lizenz prüfen).
- Lokales TeX Live 2023 reicht **nicht** (xcolor zu alt, TeX-Gyre-OTF fehlen) → Kompilieren im Docker-Image `texlive/texlive` (aktuelles TeX Live, enthält auch `ltx-talk`, `media9nf`, `exerquiz`).
- Prüfen: Ist `tubaf-beamer` mit `\DocumentMetadata`/Tagging kompatibel? (Erwartung: nein, da Beamer-basiert – wäre ein ehrlicher Befund für den Barrierefreiheits-Teil.)

## Dem Umsetzenden überlassen

- Falls Docker scheitert: Overleaf; sonst Quelltext zeigen und PDF aus anderer Quelle mit Vermerk.
- Konkrete Reglerparameter, Animationsdetails, Quizfragen.
- Welches Modell für die KI-Demo verwendet wird (Prompt und Ausgabe werden ohnehin abgelegt).
