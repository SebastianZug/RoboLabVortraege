<!--
author:   Sebastian Zug

email:    sebastian.zug@informatik.tu-freiberg.de

version:  1.0.0

language: de

narrator: Deutsch Female

icon:     https://media.aubi-plus.com/institution/thumbnail/3f3de48-technische-universitaet-bergakademie-freiberg-logo.jpg

comment:  Ein fairer Vergleich von LaTeX Beamer und LiaScript für Lehrende: Animation, Video, Interaktivität, Barrierefreiheit, KI-Generierbarkeit und typische Lehrsituationen.

-->

[![LiaScript](https://raw.githubusercontent.com/LiaScript/LiaScript/master/badges/course.svg)](https://liascript.github.io/course/?https://raw.githubusercontent.com/SebastianZug/RoboLabVortraege/main/130_LiaScriptVsBeamer/presentation.md#1)

# TUBAF Bits&Bytes

LiaScript vs. Beamer – Folien für die Lehre im Vergleich
----------------------------------------------------------------

Donnerstag, 17.12.2026, 17 Uhr, RoboLab der TU Bergakademie Freiberg

---------------------

Prof. Dr. Sebastian Zug (Fakultät 1)

> _Vorlesungsfolien entstehen an der Bergakademie überwiegend mit PowerPoint oder LaTeX Beamer. LiaScript verfolgt einen anderen Ansatz: Folien, Skript und interaktive Übung aus einer Markdown-Datei, dargestellt im Browser. Der Vortrag stellt beide textbasierten Werkzeuge ohne Vorkenntnisse vor, prüft den aktuellen Stand von Beamer bei Animation, Video, Interaktivität und Barrierefreiheit, fragt nach der KI-Generierbarkeit und ordnet die Werkzeuge typischen Lehrsituationen zu. Ziel ist keine Bekehrung, sondern eine begründete Antwort auf die Frage: Welches Werkzeug für welche Lehrsituation?_
>
> _Hinweis in eigener Sache: Der Vortragende entwickelt LiaScript mit. Beamer bekommt deshalb heute bewusst die beste Bühne – mit der offiziellen TUBAF-Vorlage und dem jeweils besten Viewer._

## 1. Einstieg

Öffnen Sie diesen Vortrag auf Ihrem Smartphone – die Umfragen laufen live im **LiaScript-Klassenraum**:

[qr-code](https://liascript.github.io/course/?https://raw.githubusercontent.com/SebastianZug/RoboLabVortraege/main/130_LiaScriptVsBeamer/presentation.md#1 "Link zum Vortrag")

> Kein WLAN? Dann stimmen wir per Handzeichen ab.

---------------------

**Womit erstellen Sie Ihre Lehrfolien überwiegend?**

- [(powerpoint)] PowerPoint / Impress / Keynote
- [(beamer)] LaTeX Beamer
- [(liascript)] LiaScript / Markdown-basiert
- [(sonstiges)] Etwas anderes (Tafel, Overleaf-Vorlage, Jupyter, …)
- [(keine)] Ich halte keine Lehrveranstaltungen

---------------------

**Was ist Ihnen bei Lehrmaterial am wichtigsten?**

- [[layout]] Präzises Layout und Typografie
- [[druck]] Druckbares Skript für die Studierenden
- [[interaktiv]] Interaktivität (Quiz, Code, Simulation)
- [[barrierefrei]] Barrierefreiheit
- [[aufwand]] Geringer Erstellungsaufwand
- [[nachnutzung]] Nachnutzung und Austausch mit Kolleg:innen

## 2. Zwei Philosophien

Beide Werkzeuge haben etwas gemeinsam, das sie von PowerPoint unterscheidet: **Die Quelle ist reiner Text.** Struktur und Inhalt werden beschrieben, nicht gezeichnet. Der Unterschied liegt darin, _was_ am Ende entsteht.

```ascii
       LaTeX Beamer                          LiaScript

 +-------------------+               +-------------------+
 | vorlesung.tex     |               | vorlesung.md      |
 | Text und Befehle  |               | Markdown          |
 +---------+---------+               +---------+---------+
           |                                   |
           | lualatex, lokal                   | kein Build
           v                                   v
 +-------------------+               +-------------------+
 | vorlesung.pdf     |               | Browser rendert   |
 | festes Layout,    |               | Folie, Skript     |
 | Seite für Seite   |               | oder Vorlesen     |
 +---------+---------+               +---------+---------+
           |                                   |
           v                                   v
   Der PDF-Viewer entscheidet,         Der Browser entscheidet,
   was sich bewegt                     was sich bewegt
```

### Dieselbe Folie in beiden Welten

Unser durchlaufendes Beispiel für heute: der **PID-Regler** – ein Klassiker aus der Regelungstechnik, mit Formel, schrittweiser Erklärung und Diagramm.

<section style="display: flex; flex-wrap: wrap; gap: 1.5rem;">

<div style="flex: 1; min-width: 350px;">

**Beamer** (Vorlage `tubaf-beamer`, [Quelltext](beamer/01_basis.tex), [PDF](beamer/01_basis.pdf))

```latex
\documentclass[foot-trapezoid]{tubaf-beamer}
\usepackage[sans]{tubaf-fonts}
\title{Der PID-Regler}

\begin{document}
\begin{frame}{Regelkreis und Regelgesetz}
  \begin{itemize}
    \item<1-> Regelabweichung: $e(t) = w(t) - y(t)$
    \item<2-> \alert<2>{P}-Anteil reagiert auf die aktuelle Abweichung
    \item<3-> \alert<3>{I}-Anteil summiert vergangene Abweichungen
    \item<4-> \alert<4>{D}-Anteil reagiert auf die Änderungsrate
  \end{itemize}
  \uncover<5->{\[ u(t) = K_p e(t) + K_i \int_0^t e(\tau)\,d\tau
                       + K_d \frac{de(t)}{dt} \]}
\end{frame}
\end{document}
```

</div>

<div style="flex: 1; min-width: 350px;">

**LiaScript** (diese Datei, [Quelltext](https://github.com/SebastianZug/RoboLabVortraege/blob/main/130_LiaScriptVsBeamer/presentation.md))

```markdown
## Regelkreis und Regelgesetz

* Regelabweichung: $e(t) = w(t) - y(t)$

    {{1}}
* **P**-Anteil reagiert auf die aktuelle Abweichung

    {{2}}
* **I**-Anteil summiert vergangene Abweichungen

    {{3}}
* **D**-Anteil reagiert auf die Änderungsrate

    {{4}}
$$
u(t) = K_p e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d \frac{de(t)}{dt}
$$
```

</div>

</section>

> **Beobachtung:** Beide Quellen sind ähnlich lang und lesbar. Beamer beschreibt _Seiten_ (jede Overlay-Stufe wird eine eigene PDF-Seite), LiaScript beschreibt _Zustände_ eines Dokuments, das zugleich Folie, Skript und Vorlesetext ist. (Auch Beamer kann aus einer Quelle Folien _und_ Skript erzeugen – mit `beamerarticle` und `\mode<article>`.)

### Das Ergebnis in LiaScript

Regelabweichung: $e(t) = w(t) - y(t)$

    {{1}}
* **P**-Anteil reagiert auf die aktuelle Abweichung

    {{2}}
* **I**-Anteil summiert vergangene Abweichungen

    {{3}}
* **D**-Anteil reagiert auf die Änderungsrate

    {{4}}
$$
u(t) = K_p\, e(t) + K_i \int_0^t e(\tau)\,\mathrm{d}\tau + K_d\, \frac{\mathrm{d}e(t)}{\mathrm{d}t}
$$

    {{5}}
> Probieren Sie oben rechts den Wechsel zwischen **Präsentation**, **Folien** und **Lehrbuch** – dieselbe Quelle, drei Darstellungen.

## 3. Was geht heute?

Für jedes Feature zeigen wir zuerst **Beamer in Bestform** und dann das Gegenstück in LiaScript. Alle Beamer-Beispiele nutzen die offizielle Vorlage [TUBAF-LaTeX v3.2.0](https://tu-freiberg.de/tubaf-latex) und wurden mit aktuellem TeX Live gebaut ([Quelltexte und PDFs](https://github.com/SebastianZug/RoboLabVortraege/tree/main/130_LiaScriptVsBeamer/beamer)).

| Feature                  | Beamer                                                    | LiaScript                          |
| :----------------------- | :-------------------------------------------------------- | :--------------------------------- |
| Schrittweises Aufdecken  | Overlays `\pause`, `<2->` (Kern von Beamer)               | Effekte `{{1}}`, `{{2-3}}`         |
| Animation                | Paket [`animate`](https://ctan.org/pkg/animate)           | Effekte, Diagramme, Skripte        |
| Video                    | Paket [`media9nf`](https://ctan.org/pkg/media9nf)         | `!?[Titel](video.mp4)`             |
| Quiz mit Auswertung      | Paket [`exerquiz`](https://ctan.org/pkg/exerquiz) (AcroTeX) | `[( )]`, `[[ ]]`, Lückentexte, …  |
| Barrierefreiheit         | Tagged PDF, [`ltx-talk`](https://ctan.org/pkg/ltx-talk)   | HTML-Struktur, Vorlesefunktion     |

### Overlays und Formeln

**Beamer** ist hier zu Hause: Overlays (`\pause`, `\only<2->`, `\alert<3>`) sind seit 2003 Kern der Klasse, und kein Werkzeug setzt Formeln schöner als TeX.

* Overlays sind einfach **zusätzliche PDF-Seiten** – sie funktionieren deshalb in _jedem_ Viewer, auf dem Handy und im Druck.
* Kehrseite: Aus 3 Folien mit je 5 Stufen werden 15 PDF-Seiten; im Handout muss man sie mit der Option `handout` wieder zusammenfalten.

**LiaScript** nutzt für Formeln [KaTeX](https://katex.org/) – die LaTeX-Mathe-Syntax bleibt also gleich:

$$
G(s) = \frac{1}{(T_1 s + 1)(T_2 s + 1)}, \qquad T_1 = 1\,\mathrm{s},\; T_2 = 0{,}5\,\mathrm{s}
$$

> **Punkt für Beamer:** Typografie und Formelsatz. KaTeX deckt die übliche Lehrmathematik ab, aber nicht jedes Paket (z. B. `tikz`, `siunitx`, eigene Makropakete).

### Animation

**Beamer, viewerunabhängig:** Der schrittweise Aufbau eines Diagramms per Overlays – P, dann PI, dann PID – funktioniert in jedem Viewer und im Druck ([01_basis.pdf](beamer/01_basis.pdf), Folie 3). Für die meisten Lehrsituationen reicht das völlig.

**Beamer mit [`animate`](https://ctan.org/pkg/animate):** Echte Bewegung. Eine Bildfolge (hier 30 Frames der Sprungantwort; mit `animateinline` auch vektorbasiert aus TikZ/pgfplots) wird in das PDF eingebettet und per PDF-JavaScript abgespielt.

```latex
\usepackage{animate}
\animategraphics[controls, loop, width=0.8\linewidth]{6}{../assets/frames/step_}{000}{029}
```

[Demo-PDF öffnen](beamer/02_animate.pdf) – laut Doku unterstützt von Acrobat, Okular, PDF-XChange, Foxit und pdf.js (ab Firefox 130), **nicht** auf Mobilgeräten. Unser Test: läuft in Acrobat und Firefox, **nicht** in Chrome und **nicht** in Okular 23.08 – trotz Nennung in der Doku.

---------------------

**LiaScript**: Diagramme entstehen direkt aus Tabellen – die Sprungantwort ist hier eine Markdown-Tabelle, die der Browser als interaktives Diagramm zeichnet (Zoom, Tooltip, Legende zum Ein- und Ausblenden):

<!--
data-type="line"
data-show
data-title="Sprungantwort einer PT2-Strecke"
data-xlabel="Zeit t in s"
data-ylabel="Regelgröße y(t)"
aria-label="Sprungantwort: P-Regler bleibt bei 0,67, PI überschwingt auf 1,14, PID erreicht 1,0 mit 6 % Überschwingen"
-->
| t in s |    P |   PI |  PID |
| -----: | ---: | ---: | ---: |
|    0.0 | 0.00 | 0.00 | 0.00 |
|    0.4 | 0.24 | 0.28 | 0.33 |
|    0.8 | 0.54 | 0.72 | 0.72 |
|    1.2 | 0.69 | 1.03 | 0.94 |
|    1.6 | 0.72 | 1.14 | 1.04 |
|    2.0 | 0.70 | 1.12 | 1.06 |
|    2.4 | 0.68 | 1.06 | 1.05 |
|    2.8 | 0.66 | 1.00 | 1.04 |
|    3.2 | 0.66 | 0.98 | 1.03 |
|    3.6 | 0.66 | 0.98 | 1.02 |
|    4.0 | 0.67 | 0.99 | 1.02 |
|    4.8 | 0.67 | 1.00 | 1.01 |
|    5.6 | 0.67 | 1.00 | 1.00 |
|    6.4 | 0.67 | 1.00 | 1.00 |
|    8.0 | 0.67 | 1.00 | 1.00 |
|   10.0 | 0.67 | 1.00 | 1.00 |

### Ausführbarer Code statt Animation

Was in einem PDF grundsätzlich nicht geht: **Die Studierenden verändern selbst die Parameter.** Ändern Sie $K_p$, $K_i$, $K_d$ und führen Sie den Code aus – er läuft komplett im Browser.

```js +pid.js
const Kp = 3.0, Ki = 2.0, Kd = 0.8;   // Reglerparameter
const T1 = 1.0, T2 = 0.5, dt = 0.05;  // PT2-Strecke

let x1 = 0, x2 = 0, integ = 0, ePrev = 1, yMax = 0;
for (let t = 0; t < 10; t += dt) {
  const e = 1 - x2;
  integ += e * dt;
  const u = Kp * e + Ki * integ + Kd * (e - ePrev) / dt;
  ePrev = e;
  x1 += dt * (u - x1) / T1;
  x2 += dt * (x1 - x2) / T2;
  yMax = Math.max(yMax, x2);
}
`Endwert: ${x2.toFixed(3)}, Überschwingen: ${((yMax - 1) * 100).toFixed(1)} %`;
```
<script>@input</script>

> Für Python, C++ oder Java bindet LiaScript über Templates externe Ausführungsumgebungen ein (z. B. [CodeRunner](https://github.com/LiaScript/CodeRunner)) – das braucht dann allerdings einen Server.

### Video

**Beamer**, drei Wege:

* **Im Hörsaal am eigenen Rechner:** Das Beamer-eigene Paket `multimedia` (`\movie`) zusammen mit einem Presenter wie [pdfpc](https://pdfpc.github.io/) spielt Videos ab – oder ein Link startet einen externen Player. Das ist die verbreitete Praxis.
* **Eingebettet ins PDF:** Die Video-Wiedergabe von `media9` hing am Flash Player und ist mit ihm verschwunden (für 3D-Inhalte in Acrobat wird `media9` weiter genutzt). Der Nachfolger [`media9nf`](https://ctan.org/pkg/media9nf) bettet MP4 direkt ein – laut Doku spielen es nur Viewer mit _RichMedia_-Unterstützung (Acrobat, Okular). Unser Test: läuft in Okular und Firefox, in Chrome erscheint nur der Platzhalter, in Acrobat (Windows-VM) blieb die Videofläche schwarz.
* **Für die Studierenden zu Hause:** Ein Link auf das Video.

```latex
\usepackage{media9nf}
\includemedia[width=0.8\linewidth, height=0.45\linewidth, activate=pageopen,
  addresource=pid_step.mp4]{\fbox{Video}}{pid_step.mp4}
```

[Demo-PDF öffnen](beamer/03_video.pdf)

---------------------

**LiaScript**: Ein Ausrufezeichen und ein Fragezeichen vor dem Link – der Browser spielt ab, auch YouTube, Vimeo oder TIB AV-Portal:

```markdown
!?[Sprungantwort](assets/pid_step.mp4)
```

!?[Sprungantwort von P-, PI- und PID-Regler](assets/pid_step.mp4)

### Quiz mit Auswertung

**Beamer**: Mit dem AcroTeX-Paket [`exerquiz`](https://ctan.org/pkg/exerquiz) lassen sich Quizze mit Auswertung in ein PDF einbetten. Die Auswertung ist PDF-JavaScript – in unserem Test lief sie in Acrobat und Chrome, in Firefox mit unsichtbaren Schaltflächen, in Okular gar nicht. Und: AcroTeX ist **nicht Teil von TeX Live**, sondern muss aus dem Zusatz-Repository `tlcontrib` installiert werden (`tlmgr --repository https://contrib.texlive.info/current install acrotex`).

```latex
\usepackage[ngerman]{exerquiz}
\useBeginQuizButton  % Schaltflächen statt rotem Text
\useEndQuizButton
\begin{quiz*}{pidquiz}
Welcher Anteil beseitigt die bleibende Regelabweichung?
\begin{answers}{3}
\Ans0 P-Anteil & \Ans1 I-Anteil & \Ans0 D-Anteil
\end{answers}
\end{quiz*}
\ScoreField\currQuiz\eqButton\currQuiz
```

[Demo-PDF öffnen](beamer/04_quiz.pdf) – Bedienung: erst **Begin Quiz**, dann antworten, dann **End Quiz**. Wer direkt antwortet, bekommt „You must initialize the Quiz!“. In Firefox funktioniert die Auswertung, die Schaltflächen sind dort aber unsichtbar.

---------------------

**LiaScript**: Quizze sind Teil der Sprache. Im Klassenraum sehen alle Teilnehmenden anonym die Verteilung der Antworten.

Ein reiner P-Regler erreicht den Sollwert nicht – es bleibt eine Regelabweichung. Welcher Anteil beseitigt sie?

<!-- data-text-solved="Richtig – der I-Anteil integriert, solange e(t) ≠ 0 ist." -->
- [( )] Der P-Anteil, wenn man $K_p$ nur groß genug wählt
- [(X)] Der I-Anteil
- [( )] Der D-Anteil
***************************************************************

Der I-Anteil wächst, solange $e(t) \neq 0$ ist – erst bei $e = 0$ bleibt er konstant. Ein größeres $K_p$ verkleinert die bleibende Abweichung nur (im Beispiel: $1/(1+K_p) = 1/3$ bei $K_p = 2$) und macht den Kreis schwingungsanfälliger.

***************************************************************

### Barrierefreiheit

Was heißt „getaggtes PDF“? Neben dem sichtbaren Seitenbild enthält das PDF eine **unsichtbare Strukturbeschreibung** – ähnlich wie HTML:

```text
Dokument
├── Überschrift (H1): PID-Regler
├── Liste
│   ├── Eintrag: Proportionalanteil
│   └── Eintrag: Integralanteil
├── Formel: u(t) = Kp·e(t) + …   (mit Lesefassung)
└── Abbildung: Alt-Text "Sprungantwort mit Überschwingen"
```

Wozu? Screenreader lesen in der richtigen Reihenfolge vor, Text kann auf dem Handy neu umbrechen, Kopieren und Suchen funktioniert zuverlässig – und öffentliche Stellen (auch Hochschulen) sind zunehmend zu barrierefreien Dokumenten ([PDF/UA](https://pdfa.org/resource/pdfua-in-a-nutshell/)) verpflichtet.

---------------------

**LaTeX** konnte das jahrzehntelang nicht. Das [LaTeX Tagged PDF Project](https://latex3.github.io/tagging-project/) hat das geändert: Seit TeX Live 2025 erzeugt `\DocumentMetadata{tagging=on}` getaggte PDFs – aber nicht für jede Klasse ([Status-Seite](https://latex3.github.io/tagging-project/tagging-status/)):

* **Beamer wird nicht unterstützt** ([Univ. of Utah](https://www.math.utah.edu/accessibility/latex-generated-pdfs.php), [Overleaf](https://www.overleaf.com/blog/bridging-the-accessibility-gap-why-latexs-native-pdf-tagging-matters-now)). Das betrifft auch `tubaf-beamer`, die auf Beamer aufbaut.
* Die neue Klasse [`ltx-talk`](https://ctan.org/pkg/ltx-talk) bietet eine Beamer-ähnliche Syntax mit Tagging – sie ist allerdings noch jung (Version 0.6.16 vom 08.12.2026, benötigt LaTeX ab Juni 2026). Unsere Overlays aus der Beamer-Demo liefen unverändert.

Unser Test mit den Demo-Dateien:

| Datei                                          | Ergebnis                                                                 |
| :--------------------------------------------- | :----------------------------------------------------------------------- |
| [01_basis.pdf](beamer/01_basis.pdf)            | `tubaf-beamer`: baut, **nicht getaggt**                                  |
| [05_tagged.tex](beamer/05_tagged.tex)          | `tubaf-beamer` + `\DocumentMetadata`: **Abbruch** mit `The beamer class is not compatible with \DocumentMetadata` |
| [06_ltxtalk.pdf](beamer/06_ltxtalk.pdf)        | `ltx-talk` 0.6.16: baut, **getaggt** (PDF 2.0) – aber ohne TUBAF-Layout   |

---------------------

**LiaScript** erzeugt HTML – die Struktur (Überschriften, Listen, Alternativtexte) ist dort von Haus aus vorhanden. Dazu kommt eine **Vorlesefunktion**: Kommentare werden zu gesprochenem Text.

    --{{1}}--
Dieser Absatz wird im Präsentationsmodus vorgelesen. Im Lehrbuchmodus erscheint er als normaler Text. Auch Formeln werden seit LiaScript 2.2 automatisch in Sprache übersetzt.

    {{1}}
> **Ehrlicherweise:** HTML ist nicht automatisch barrierefrei. Fehlende Alternativtexte, Diagramme, die nur über Farbe funktionieren, oder Animationen, die sich nur mit der Maus bedienen lassen, sind auch in LiaScript ein Problem – und liegen in der Verantwortung der Autor:innen.

### Zwischenstand: Die Viewer-Matrix

Wo funktioniert was? Getestet mit den Demo-PDFs aus diesem Ordner – öffnen Sie sie gern selbst auf Ihrem Gerät (✅ funktioniert, ⚠️ eingeschränkt, ❌ nicht, ? live im Vortrag).

| Demo                                          | Acrobat Reader | Okular | Evince | Firefox (pdf.js) | Chrome | Ihr Handy | LiaScript im Browser |
| :-------------------------------------------- | :------------: | :----: | :----: | :--------------: | :----: | :-------: | :------------------: |
| [Overlays](beamer/01_basis.pdf)               | ✅ | ✅ |   ?    |        ✅         | ✅ |     ?     |          ✅           |
| [Animation](beamer/02_animate.pdf)            | ✅ |   ❌   |   ?    |        ✅         |   ❌   |     ?     |          ✅           |
| [Video](beamer/03_video.pdf)                  | ❌ |   ✅   |   ?    | ✅ | ❌ |     ?     |          ✅           |
| [Quiz](beamer/04_quiz.pdf)                    | ✅ | ❌ |   ?    |        ⚠️        | ✅ |     ?     |          ✅           |

> **Befund:** Beamer _kann_ erstaunlich viel – **wenn** das Publikum den richtigen Viewer nutzt. Die Gegenfrage an uns Lehrende: Womit öffnen Ihre Studierenden Ihre PDFs?

## 4. KI-Generierbarkeit

Text-basierte Formate haben einen Vorteil, der vor drei Jahren noch keine Rolle spielte: **Sprachmodelle können sie schreiben und lesen.** Wir haben einem Modell (Claude Opus 5.5, jeweils ohne Vorkontext) denselben Auftrag in beiden Formaten gegeben ([Prompt und unbearbeitete Ausgaben](https://github.com/SebastianZug/RoboLabVortraege/tree/main/130_LiaScriptVsBeamer/ki)):

> Erstelle 3 Folien zum PID-Regler für Erstsemester. Die Folien sollen enthalten: (1) die Formel des PID-Regelgesetzes, (2) eine Aufzählung der drei Anteile, die schrittweise aufgedeckt wird, (3) eine Verständnisfrage mit Auswertung, welcher Anteil die bleibende Regelabweichung beseitigt.

| Ausgabe                                                       | Ergebnis                                                                                                                                         |
| :------------------------------------------------------------ | :----------------------------------------------------------------------------------------------------------------------------------------------- |
| [Beamer](ki/beamer_roh.tex) ([PDF](ki/beamer_roh.pdf))         | ✅ Kompiliert mit pdfLaTeX auf Anhieb, keine Warnung. Die „Auswertung“ ist ein aufgedeckter Block – mehr geht im PDF ohne Spezialpaket nicht. Standard-Theme statt TUBAF. |
| [LiaScript ohne Hilfe](ki/liascript_roh.md)                   | ✅ Rendert, echtes Quiz mit Auswertung. Aber: Sprechertexte an der falschen Stelle, fehlende `version` – Fehler, die man nur beim Hinschauen bemerkt. |
| [LiaScript mit Skill](ki/liascript_mit_skill.md)              | ✅ Rendert, Sprechertexte korrekt, Quiz mit eigenem Feedback, Versuchslimit und plausiblem Distraktor.                                            |

### Was folgt daraus?

| Kriterium                          | Beamer                                                                                  | LiaScript                                                                               |
| :--------------------------------- | :-------------------------------------------------------------------------------------- | :-------------------------------------------------------------------------------------- |
| Trainingsdaten                     | **Riesig** – jahrzehntelang auf arXiv, GitHub, TeX.SX                                   | Klein – die Modelle kennen die Syntax nur teilweise                                     |
| Fehlerbild                         | Compiler meldet Fehler – Layoutprobleme aber nur als Warnung im Log (unsere eigene Animations-Demo: `Overfull \vbox (5.37pt too high)`), die ein Modell ohne Blick auf das PDF nicht bewertet | Rendert praktisch immer – Fehler sind „still“ (falsche Effekte, sichtbare Lösung)        |
| Hilfsmittel für Agenten            | Compiler-Log als Rückmeldung                                                            | [Agent-Skills](https://github.com/LiaScript), `agent:`-Links im Devserver               |
| KI als **Leser** (Tutor, Suche)    | Die `.tex`-Quelle liest jedes Modell gut. Verteilt wird aber meist das PDF – daraus gehen Formeln und Reihenfolge oft verloren (getaggte PDFs helfen) | Verteilte Fassung und Quelle sind identisch – Markdown versteht jedes Modell |
| Interaktive Elemente               | Quiz/Video/Animation nur über Spezialpakete → selten generiert                          | Teil der Sprache → werden mitgeneriert                                                  |

> **Für die Lehre:** Beide Formate eignen sich für KI-gestützte Erstellung – sehr viel besser als PowerPoint. Der Unterschied liegt in der Fehlerkontrolle: Bei Beamer meldet der Compiler viele Fehler; bei LiaScript muss man hinschauen – und bei beiden lohnt ein Blick auf das Ergebnis.

## 5. Lehrsituationen

Jetzt zur eigentlichen Frage. Für fünf typische Situationen sammeln wir Argumente – **Sie** stimmen ab (im Klassenraum oder per Handzeichen), danach sage ich, was ich denke.

### Vorlesung im Hörsaal

| Beamer                                                      | LiaScript                                                        |
| :---------------------------------------------------------- | :--------------------------------------------------------------- |
| ✅ Läuft offline, überall, ohne Überraschungen               | ✅ Live-Umfragen und Quizze im Klassenraum                        |
| ✅ Exaktes Layout auf dem Beamer                             | ✅ Code und Simulationen live verändern                           |
| ❌ Interaktion mit dem Publikum braucht externe Tools        | ❌ Browser, ggf. WLAN und CDN nötig – ein Risiko im Hörsaal       |

Was passt für Ihre Vorlesung besser?

- [(beamer)] Beamer
- [(liascript)] LiaScript
- [(egal)] Kein klarer Unterschied

    {{1}}
> **Meine Einschätzung:** Unentschieden. Wer Interaktion will, gewinnt mit LiaScript; wer maximale Verlässlichkeit braucht, mit Beamer. (LiaScript lässt sich als PWA auch offline nutzen – vorher testen!)

### Selbststudium und Skript

| Beamer                                                         | LiaScript                                                          |
| :------------------------------------------------------------- | :----------------------------------------------------------------- |
| ✅ PDF lässt sich überall ablegen, annotieren, archivieren      | ✅ Folie und Skript aus einer Quelle – ohne Zusatzaufwand (Lehrbuchmodus) |
| ✅ Skript aus derselben Quelle per [`beamerarticle`](https://ctan.org/pkg/beamer) möglich – in der Praxis selten genutzt | ✅ Selbsttests mit sofortiger Rückmeldung, Vorlesefunktion          |
| ❌ Interaktive Elemente nur im passenden Viewer                  | ❌ Annotieren ist ungewohnt, Lernende müssen Online-Format mögen    |

Was passt für das Selbststudium besser?

- [(beamer)] Beamer
- [(liascript)] LiaScript
- [(egal)] Kein klarer Unterschied

    {{1}}
> **Meine Einschätzung:** Hier ist LiaScript stark – ein Dokument, das man vorliest, durchklickt und sich selbst abfragt. Das PDF bleibt aber beliebt zum Ausdrucken und Annotieren.

### Übung mit Code

| Beamer                                                   | LiaScript                                                           |
| :------------------------------------------------------- | :------------------------------------------------------------------ |
| ✅ Exzellentes Code-Listing (`listings`, `minted`)        | ✅ Code direkt im Material ausführen (JS lokal, andere per Server)   |
| ❌ Ausführen nur außerhalb – Kopieren aus dem PDF bricht oft Einrückungen | ✅ Gemeinsames Editieren im Klassenraum                    |
|                                                          | ❌ Ausführung anderer Sprachen braucht eine Server-Infrastruktur    |

Was passt für Übungen mit Code besser?

- [(beamer)] Beamer
- [(liascript)] LiaScript
- [(egal)] Kein klarer Unterschied

    {{1}}
> **Meine Einschätzung:** Klarer Punkt für LiaScript – genau für solche Übungen wurde es entwickelt.

### Druck und Prüfungsvorbereitung

| Beamer                                                         | LiaScript                                                         |
| :------------------------------------------------------------- | :---------------------------------------------------------------- |
| ✅ Druckbild exakt wie gewollt, Handouts per Option `handout`   | ✅ PDF-Export vorhanden                                           |
| ✅ Langzeitstabil: Ein PDF von 2005 öffnet heute noch            | ❌ Druckqualität und Seitenumbrüche deutlich schwächer            |
| ✅ TUBAF-Vorlagen auch für Klausuren (`tubaf-exam`)             | ❌ Darstellung hängt von künftigen Browsern und Interpretern ab   |

Was passt für Druck und Prüfung besser?

- [(beamer)] Beamer
- [(liascript)] LiaScript
- [(egal)] Kein klarer Unterschied

    {{1}}
> **Meine Einschätzung:** Klarer Punkt für Beamer.

### Fachvortrag und Konferenz

| Beamer                                                              | LiaScript                                                    |
| :------------------------------------------------------------------ | :----------------------------------------------------------- |
| ✅ Etablierter Standard in vielen Disziplinen                        | ✅ Live-Demos und Umfragen im Vortrag                         |
| ✅ PDF läuft auf jedem fremden Präsentationsrechner                  | ❌ Fremder Rechner + fremdes WLAN = Risiko                    |
| ✅ Folien direkt als Proceedings-Anhang verwendbar                   | ❌ Ungewohnt für das Publikum, weniger Layoutkontrolle        |

Was passt für den Fachvortrag besser?

- [(beamer)] Beamer
- [(liascript)] LiaScript
- [(egal)] Kein klarer Unterschied

    {{1}}
> **Meine Einschätzung:** Punkt für Beamer – außer, die Interaktion mit dem Publikum ist selbst der Kern des Vortrags (wie heute).

## 6. Fazit

| Lehrsituation               | Eher Beamer | Eher LiaScript |
| :-------------------------- | :---------: | :------------: |
| Vorlesung im Hörsaal        |     (✓)     |      (✓)       |
| Selbststudium und Skript    |             |       ✓        |
| Übung mit Code              |             |       ✓        |
| Druck und Prüfung           |      ✓      |                |
| Fachvortrag und Konferenz   |      ✓      |                |

**Ehrliche Schwächen – auf beiden Seiten**

<section style="display: flex; flex-wrap: wrap; gap: 1.5rem;">

<div style="flex: 1; min-width: 300px;">

**Beamer**

* Multimedia und Interaktivität hängen am Viewer – meist an Acrobat
* Beamer ist nicht taggbar → Barrierefreiheit nur über die junge Klasse `ltx-talk`
* Skript aus derselben Quelle geht (`beamerarticle`), verlangt aber Disziplin beim Schreiben – oft entsteht doch ein zweites Dokument
* Einstieg in LaTeX ist steil

</div>

<div style="flex: 1; min-width: 300px;">

**LiaScript**

* Weniger Kontrolle über Layout und Typografie
* PDF- und Druckqualität deutlich schwächer
* Abhängig von Browser, CDN-Importen und dem Interpreter
* Kleinere Community, weniger Trainingsdaten für KI

</div>

</section>

**Stärken in einem Satz:** Beamer punktet mit Typografie, Langzeitstabilität und einer riesigen Community samt TUBAF-Vorlagen; LiaScript mit Interaktivität, einer Quelle für Folie, Skript und Vorlesetext sowie dem Export nach SCORM für OPAL und Moodle.

**Gemeinsam ist beiden:** Text als Quelle, Versionierung mit Git, Nachnutzung als OER, LaTeX-Mathe – und beide sind gut KI-generierbar.

---------------------

**Und jetzt Sie:** Was nehmen Sie für Ihre nächste Lehrveranstaltung mit? (Klassenraum oder Handzeichen)

- [(beamer)] Ich bleibe bei Beamer / steige auf Beamer um
- [(liascript)] Ich probiere LiaScript für einen Teil aus
- [(beides)] Ich kombiniere beides je nach Situation
- [(nichts)] Ich bleibe bei meinem bisherigen Werkzeug

## Links und Quellen

**TUBAF**

* [TUBAF-LaTeX (Vorlagen inkl. `tubaf-beamer`)](https://tu-freiberg.de/tubaf-latex) – gepflegt von der LaTeX-Nutzergruppe der TUBAF
* [LiaScript-Kurse des Instituts für Informatik](https://github.com/TUBAF-IfI-LiaScript)

**Beamer und LaTeX**

* [animate](https://ctan.org/pkg/animate), [media9nf](https://ctan.org/pkg/media9nf), [exerquiz](https://ctan.org/pkg/exerquiz), [ltx-talk](https://ctan.org/pkg/ltx-talk) auf CTAN
* [LaTeX Tagged PDF Project – Status](https://latex3.github.io/tagging-project/tagging-status/)
* [Overleaf: Why LaTeX's native PDF tagging matters now](https://www.overleaf.com/blog/bridging-the-accessibility-gap-why-latexs-native-pdf-tagging-matters-now)
* [University of Utah: Accessible LaTeX Generated PDFs](https://www.math.utah.edu/accessibility/latex-generated-pdfs.php)

**LiaScript**

* [LiaScript-Dokumentation](https://liascript.github.io/course/?https://raw.githubusercontent.com/liaScript/docs/master/README.md)
* [LiaScript-Devserver und Exporter](https://www.npmjs.com/package/@liascript/devserver)
* Frühere Bits&Bytes-Vorträge: [LiaScript – Neue Features](https://liascript.github.io/course/?https://raw.githubusercontent.com/SebastianZug/RoboLabVortraege/main/45_LiaScript/presentation.md#1), [Word vs. LaTeX](https://liascript.github.io/course/?https://raw.githubusercontent.com/SebastianZug/RoboLabVortraege/main/82_LatexUndWord/presentation.md#1)
