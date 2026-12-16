# Prompt für den KI-Vergleich

Derselbe Prompt wurde dreimal an frische Agenten ohne Projektkontext gegeben; nur `<FORMAT>` wechselt.

> Erstelle 3 Folien zum PID-Regler für Erstsemester im Format **<FORMAT>**. Die Folien sollen enthalten: (1) die Formel des PID-Regelgesetzes, (2) eine Aufzählung der drei Anteile, die schrittweise aufgedeckt wird, (3) eine Verständnisfrage mit Auswertung, welcher Anteil die bleibende Regelabweichung beseitigt. Gib nur den vollständigen Quelltext aus, ohne Erklärungen.

| Datei                     | `<FORMAT>`                       | Hilfsmittel                         |
| ------------------------- | -------------------------------- | ----------------------------------- |
| `beamer_roh.tex`          | LaTeX Beamer                     | keine                               |
| `liascript_roh.md`        | LiaScript (Markdown)             | keine                               |
| `liascript_mit_skill.md`  | LiaScript (Markdown)             | LiaScript-Syntax-Skill des Agenten  |
