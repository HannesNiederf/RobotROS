# ADR 0011: Auftragsverwaltung 2 (Korb-Zustand, leerer Korb, Prüfung beim Start, Prioritätsstufen, Pause)

Status: angenommen (Entscheidungen von Hannes am 30.11.2026, 21:19; umgesetzt von Claude). Ändert
Spezifikation §9.3 (Prüfungen beim Anlegen, Reservierung) und D-14 (Priorität 0–9).

## Entscheidungen
1. **Korb-Zustand** `EMPTY` / `FULL` / `PROCESSING` (wird befüllt oder entleert), dazu `UNKNOWN` für Körbe ohne
   Angabe. Der Zustand gehört zum Korb (`carts.fill_state`) und wandert mit ihm. Der Bediener setzt ihn auf der
   Seite Stationen (`/mission/set_cart_fill`, neuer Dienst `SetCartFill`). Ein Korb in Bearbeitung wird nie
   abgeholt.
2. **Auftrag „leeren Korb bringen“** (`CreateOrder.type = FETCH_EMPTY`, gespeichert als TRANSPORT mit
   `source_rule = NEAREST_EMPTY`): Die Quelle wird erst beim Start gewählt, unter allen freigegebenen Abstellplätzen
   mit leerem Korb, die nicht im laufenden Auftrag stecken. Kriterium: kürzester Weg Roboter → Abholpunkt →
   Abstellpunkt. **Vorerst als Luftlinie** zwischen den Vorprüfpunkten; Weglängen aus dem Nav2-Planer folgen.
3. **Prüfung kurz vor dem Start statt beim Anlegen.** Beim Anlegen prüft die Mission nur noch, ob die Stationen
   existieren und Abstellplätze sind, Quelle ≠ Ziel (E303) und ob eine Karte aktiv ist. Korb an der Quelle, Zustand
   und freies Ziel prüft sie vor jedem Start. Wartende Aufträge reservieren nichts mehr, nur der laufende. Ist ein
   Auftrag nicht startbereit, bleibt er `QUEUED` mit sichtbarem Grund (`Order.wait_reason`: `DEST_OCCUPIED`,
   `DEST_DISABLED`, `DEST_BUSY`, `SOURCE_NO_CART`, `SOURCE_PROCESSING`, `SOURCE_DISABLED`, `SOURCE_BUSY`,
   `NO_EMPTY_CART`), und der nächste startbereite Auftrag läuft vor. E301/E302 gibt es beim Anlegen nur noch für
   Stationen, die keine Abstellplätze sind; der Slot-Check am Platz (D-37) meldet sie weiterhin.
4. **Prioritäten:** drei Stufen normal (3), eilig (6), sofort (9). Gespeichert bleibt eine Zahl (alte Aufträge 0–9
   werden auf die Stufen abgebildet: ≥ 9 sofort, ≥ 6 eilig, sonst normal). Innerhalb einer Stufe zählt die Position
   (`orders.sort_key`, anfangs die Anlegereihenfolge); `OrderAction MOVE_UP` / `MOVE_DOWN` tauscht mit dem Nachbarn
   derselben Stufe.
5. **Pausieren:** `OrderAction PAUSE` / `UNPAUSE` für wartende Aufträge (`orders.paused`); pausierte Aufträge
   werden übersprungen.

## Umsetzung
`sql/003_orders_v2.sql` (Spalten `carts.fill_state`, `orders.paused`, `sort_key`, `wait_reason`, `source_rule`),
`core/mission.py` (`_start_check`, `_pick_next`), `mission_manager` (Dienst `set_cart_fill`, neue Felder in `Order`
und `Station`), Oberfläche: Auftragsart, Prioritätsstufen, Wartegrund, Pausieren und Verschieben in der Liste,
Korb-Zustand auf der Seite Stationen, Farbe der Stationen auf der Karte (weiß frei, hell leer, braun voll, orange in
Bearbeitung, grau unbekannt).

## Prüfung
`test_mission.py` (u. a. Warten bis das Ziel frei ist, während ein anderer Auftrag vorläuft; Wartegründe;
nächster leerer Korb; Pause, Stufen, Verschieben); `web_ui/test/mission.test.mjs`; `mission_check.py` in der CI
(nicht startbereiter Auftrag wird angenommen und wartet mit Grund, der andere läuft).
