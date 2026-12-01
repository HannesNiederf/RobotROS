# ADR 0012: Prüfung „Korb steht da“ beim Abholen pausiert

Status: angenommen (Entscheidung von Hannes am 01.12.2026, 12:33: „Ich persönlich würde die Überprüfung vorerst
pausieren, denn die ist ohne genaue CAD-Maße ohnehin nicht akkurat.“). Weicht ab von D-37 (ÄM-01), dort
`cart_check_enabled` = `true` bei `SECTOR`.

## Kontext
Vor dem Abholen zählt der `docking_server` am Vorprüfpunkt die Laserpunkte im Platz-Rechteck (ADR 0009). Unter
`cart_present_min_points` meldet er E301 („Quelle ohne Wagen oder reserviert“). Beim Test am Surface am 01.12.2026
kam E301 wiederholt, obwohl die Station in der Oberfläche einen Korb hatte. Mögliche Gründe:
- In Gazebo stehen nur an S1 und S2 echte Körbe, und sie fahren nicht mit. Nach einem Transport ist der Korb in
  der Datenbank am Ziel, in Gazebo noch an der Quelle.
- Eine Station ist neben dem Gazebo-Korb eingelernt.
- Die Werte (Korbgröße 0,40 m, Rand, Mindestpunkte) sind Platzhalter bis zum CAD.

Welcher Grund im Einzelfall vorlag, ist nicht festgestellt.

## Entscheidung
`cart_check_enabled: false` in `robotros_bringup/config/docking.yaml`, auch als Vorgabe im Knoten. Die Prüfung
bleibt im Code und lässt sich mit dem Parameter wieder einschalten. Wieder einschalten, sobald Korb-CAD und
Messung C14 vorliegen.

Unverändert bleiben die Prüfung „Platz frei“ beim Abstellen (E302) und die Blockiererkennung während des
Rückwärtsfahrens.

## Folgen
- Ohne Korb an der Quelle fährt der Roboter rückwärts auf den leeren Platz, hebt und meldet das Aufnehmen als
  erfolgreich. Die Datenbank bucht dann einen Korb, den es nicht gibt. Das ist bis zum Wiedereinschalten so
  gewollt.
- `mission_check.py` liest den Parameter: Bei ausgeschalteter Prüfung bricht er den Transport zum Platz ohne Korb
  unterwegs ab, statt E301 zu erwarten.
