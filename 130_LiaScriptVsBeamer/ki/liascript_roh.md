<!--
author:   Sebastian Zug
language: de
narrator: Deutsch Female
comment:  Einführung in den PID-Regler für Erstsemester
-->

# PID-Regler

## Das PID-Regelgesetz

Der PID-Regler berechnet die Stellgröße $u(t)$ aus der Regelabweichung $e(t) = w(t) - y(t)$:

$$
u(t) = K_P \, e(t) \;+\; K_I \int_0^t e(\tau)\, d\tau \;+\; K_D \, \frac{de(t)}{dt}
$$

| Symbol | Bedeutung                         |
| ------ | --------------------------------- |
| $w(t)$ | Sollwert (Führungsgröße)          |
| $y(t)$ | Istwert (Regelgröße)              |
| $e(t)$ | Regelabweichung                   |
| $K_P, K_I, K_D$ | Verstärkungsfaktoren der drei Anteile |

--{{0}}--
Der PID-Regler setzt sich aus drei Anteilen zusammen, die jeweils auf die Regelabweichung reagieren: auf ihren aktuellen Wert, ihre Vorgeschichte und ihre Änderung.

## Die drei Anteile

{{1}}
* **P-Anteil (proportional):** $K_P \, e(t)$ – reagiert auf die *aktuelle* Abweichung. Je größer der Fehler, desto stärker der Eingriff.

{{2}}
* **I-Anteil (integral):** $K_I \int e \, d\tau$ – summiert die *vergangenen* Abweichungen auf. Solange ein Fehler besteht, wächst der Eingriff weiter.

{{3}}
* **D-Anteil (differential):** $K_D \, \dot{e}(t)$ – reagiert auf die *Änderung* der Abweichung. Er dämpft das System und wirkt Überschwingen entgegen.

    --{{1}}--
Der P-Anteil ist der direkteste Teil: Er multipliziert die aktuelle Abweichung mit einem festen Faktor.

    --{{2}}--
Der I-Anteil schaut in die Vergangenheit und integriert alle bisherigen Abweichungen.

    --{{3}}--
Der D-Anteil schaut gewissermaßen in die Zukunft, indem er auf die Änderungsrate der Abweichung reagiert.

## Verständnisfrage

Ein reiner P-Regler erreicht den Sollwert nicht exakt – es bleibt eine **bleibende Regelabweichung**. Welcher Anteil beseitigt sie?

- [( )] P-Anteil
- [(X)] I-Anteil
- [( )] D-Anteil
******************************************************************

Der **I-Anteil** integriert die Regelabweichung über die Zeit. Solange $e(t) \neq 0$ gilt, wächst das Integral weiter und erhöht die Stellgröße – bis die Abweichung vollständig verschwunden ist.

Der P-Anteil benötigt dagegen eine Abweichung $e \neq 0$, um überhaupt eine Stellgröße zu erzeugen. Der D-Anteil reagiert nur auf Änderungen und ist bei konstanter Abweichung null.

******************************************************************
