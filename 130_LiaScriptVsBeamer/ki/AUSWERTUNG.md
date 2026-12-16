# Auswertung des KI-Vergleichs

Modell: Claude Opus 5.5, je ein frischer Agent ohne Projektkontext (15.12.2026). Prompt: `prompt.md`. Ausgaben unverändert gespeichert.

| Variante                 | Baut / rendert | Korrekturen nötig | Auffälligkeiten |
| ------------------------ | -------------- | ----------------- | --------------- |
| `beamer_roh.tex`         | ✅ mit pdfLaTeX auf Anhieb, keine Warnung, keine Overfull-Box | 0 | Präambel (`inputenc`, `T1`) ist für pdfLaTeX geschrieben; mit LuaLaTeX erscheint „StellgröSSe“. „Auswertung“ ist ein aufgedeckter Block, keine echte Auswertung – im PDF ohne Spezialpaket nicht anders möglich. Standard-Theme Madrid, nicht TUBAF. |
| `liascript_roh.md`       | ✅ rendert      | 0 (funktional)    | Echtes Quiz mit Auswertung und Lösungstext. Sprechertexte stehen **nach** den Blöcken und sind eingerückt – im Lehrbuchmodus erscheinen erst alle Punkte, dann alle Erklärungen (stiller Stilfehler). `version` fehlt → Quizstand wird nicht gespeichert. |
| `liascript_mit_skill.md` | ✅ rendert      | 0                 | Sprechertext vor dem Block (korrekt), `version: 1.0.0`, Quiz mit eigenem Feedback-Text und `data-max-trials`, plausibler Distraktor („wenn $K_P$ groß genug“). |

Fazit: Alle drei Ergebnisse sind ohne Nacharbeit nutzbar. Beamer profitiert von der riesigen Trainingsbasis; die Fehler von LiaScript ohne Hilfsmittel sind „still“ (rendert, aber didaktisch schlechter). Mit Skill verschwinden sie.
