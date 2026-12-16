<!--
author:   Sebastian Zug
version:  1.0.0
language: de
narrator: Deutsch Female
comment:  PID-Regler – Einführung für Erstsemester
-->

# PID-Regler

## Das PID-Regelgesetz

--{{0}}--
Der PID-Regler berechnet die Stellgröße u aus der Regelabweichung e, also der Differenz zwischen Sollwert und Istwert.

$$
u(t) = K_P \, e(t) + K_I \int_0^t e(\tau)\, d\tau + K_D \, \frac{d e(t)}{d t}
$$

mit der Regelabweichung

$$
e(t) = w(t) - y(t)
$$

| Symbol | Bedeutung                       |
| ------ | ------------------------------- |
| $w$    | Sollwert (Führungsgröße)        |
| $y$    | Istwert (Regelgröße)            |
| $u$    | Stellgröße                      |
| $K_P, K_I, K_D$ | Verstärkungen der drei Anteile |

## Die drei Anteile

--{{1}}--
Der Proportionalanteil reagiert sofort und proportional zur aktuellen Abweichung.

{{1}}
* **P-Anteil** $K_P \, e(t)$: reagiert auf die *aktuelle* Abweichung – schnell, aber allein bleibt meist eine Restabweichung.

--{{2}}--
Der Integralanteil summiert die Abweichung über die Zeit auf und wächst, solange noch eine Abweichung besteht.

{{2}}
* **I-Anteil** $K_I \int e \, d\tau$: berücksichtigt die *vergangene* Abweichung – wirkt langsam, aber beharrlich.

--{{3}}--
Der Differentialanteil reagiert auf die Änderungsgeschwindigkeit der Abweichung und dämpft so Überschwinger.

{{3}}
* **D-Anteil** $K_D \, \frac{de}{dt}$: schätzt die *zukünftige* Entwicklung ab – dämpft, ist aber empfindlich gegenüber Messrauschen.

## Verständnisfrage

Ein Regelkreis erreicht mit einem reinen P-Regler den Sollwert nicht ganz – es bleibt eine konstante Abweichung. Welcher Anteil beseitigt diese bleibende Regelabweichung?

<!-- data-text-solved="Richtig!" data-text-failed="Leider falsch – überlege, welcher Anteil die Abweichung über die Zeit aufsummiert." data-max-trials="2" -->
- [( )] Der P-Anteil, wenn man $K_P$ ausreichend groß wählt
- [(X)] Der I-Anteil
- [( )] Der D-Anteil
- [( )] Keiner, eine bleibende Abweichung lässt sich grundsätzlich nicht vermeiden
***************************************************************************

Der **I-Anteil** integriert die Regelabweichung über die Zeit. Solange $e(t) \neq 0$ ist, wächst das Integral weiter und verändert die Stellgröße – erst bei $e = 0$ bleibt es konstant. Ein größeres $K_P$ verkleinert die bleibende Abweichung nur, beseitigt sie aber nicht und macht den Kreis schwingungsanfälliger. Der D-Anteil reagiert nur auf Änderungen und ist bei konstanter Abweichung null.

***************************************************************************
