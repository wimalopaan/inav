# INAV für zwei Voith-Schneider-Antriebe konfigurieren

Sprache: **Deutsch** | [Englisch](Twin%20VSP%20configuration.md)

Öffne im INAV Configurator die Kommandozeile (`CLI`). INAV steuert im
Doppel-VSP-Betrieb zwei Standard-PWM-Fahrtregler und vier PWM-Servos ohne `mmix`- oder
`smix`-Regeln an. Beide Fahrtregler erhalten dasselbe Gassignal. Im manuellen
Betrieb steuert Nick den Längsschub, Roll den Querschub und Gier die Drehung
des Boots. Speichere mit `save`; die Steuerung startet danach neu.
Mit `set vsp_drive_profile = STANDARD` und `save` kehrst du zum normalen
Mischer zurück.

## Einrichtung über die Kommandozeile

```text
set platform_type = BOAT
set motor_pwm_protocol = STANDARD
set servo_protocol = PWM
set failsafe_procedure = DROP
set failsafe_min_distance = 0
set fixed_wing_auto_arm = OFF
feature PWM_OUTPUT_ENABLE
feature -REVERSIBLE_MOTORS
set vsp_drive_profile = TWIN_VSP
vsp_preset TRANSVERSE 240
set vsp_1_angle = 90
set vsp_2_angle = 0
set vsp_1_sway_reversed = ON
set vsp_1_ring_limit = 70
get vsp_
save
```

Passe Abstand, Winkel, Servorichtungen und Ausschläge im Beispiel an deinen
Einbau an. `vsp_preset TRANSVERSE <abstand_mm>` setzt VSP 1 nach Backbord und
VSP 2 nach Steuerbord. `vsp_preset LONGITUDINAL <abstand_mm>` setzt VSP 1
zum Bug und VSP 2 zum Heck. Der Abstand zwischen den Rotormitten muss 2 bis
32 000 mm betragen. Der Befehl ändert nur `vsp_1_x`, `vsp_1_y`, `vsp_2_x`
und `vsp_2_y`. Passe diese vier Koordinaten bei unsymmetrischem Einbau direkt
an. Bei einem ungeraden Abstand unterscheiden sich die Beträge der beiden
Koordinaten um einen Millimeter, damit der Gesamtabstand exakt bleibt.

Jeder VSP hat einen eigenen Einbauwinkel und zwei antriebsbezogene Servoachsen:
eine Längsachse und eine Querachse. Verwende vier verschiedene Servokanäle; die
Nummerierung beginnt bei null. Servomitte und Pulsgrenzen stellst du in der
normalen Servo-Konfiguration ein. Die Richtung stellst du mit
`vsp_*_surge_reversed` und `vsp_*_sway_reversed` ein, nicht über die Rate
des Standard-Servomischers. `vsp_*_ring_limit` begrenzt den kombinierten
Ausschlag beider Achsen auf 1 bis 100 %.

Verwende reine Vorwärts-Fahrtregler, die das INAV-Standard-PWM-Signal mit
400 Hz unterstützen. Stelle `min_command` auf den gemeinsamen Stoppimpuls der
Fahrtregler. Bei niedrigem Gas bleiben die Fahrtregler auch im scharfgeschalteten
Zustand gestoppt; die Servos lassen sich im manuellen Betrieb trotzdem prüfen.
Beim Entschärfen oder Ausfall des RC-Signals stoppen beide Fahrtregler und alle
vier Servos fahren in ihre eingestellte Mitte. Nach einem Signalausfall musst du
vor der Weiterfahrt erst entschärfen und erneut scharfschalten.

## Quereinbau am Beispiel zweier Bauer-Modell-VSP

![Draufsicht mit VSP 1 an Backbord bei +90 Grad und VSP 2 an Steuerbord bei 0 Grad; Abstand 240 mm](assets/twin-vsp-transverse.de.svg)

Die Zeichnung zeigt die Draufsicht mit dem Bug oben: links Backbord,
rechts Steuerbord, in der Mitte der Schwerpunkt. Der
Punkt in jedem Antriebsumriss markiert die Rotormitte, nicht die Motor- oder
Servowelle. Abstand und Winkel sind Beispielwerte für die INAV-Konfiguration,
keine Herstellermaße oder Einbauvorgaben.

- **Position:** Miss X und Y in Millimetern vom Schwerpunkt des fahrfertig
  beladenen Boots. Positives X zeigt zum Bug, positives Y nach Steuerbord.
  `vsp_preset TRANSVERSE 240` ergibt für VSP 1 `(0, -120)` und für VSP 2
  `(0, +120)`. Liegen beide Rotormitten 40 mm hinter dem Schwerpunkt, setze
  nach dem Anwenden der Voreinstellung `vsp_1_x` und `vsp_2_x` auf `-40`.
- **Verdrehwinkel:** Miss in der Draufsicht von der Bootsachse +X zur positiven
  Längsrichtung des Antriebs (durchgezogener blauer Pfeil). Im Uhrzeigersinn ist der
  Winkel positiv: `0` zeigt zum Bug, `90` nach Steuerbord, `-90` nach Backbord
  und `180` zum Heck. In der Zeichnung gilt `vsp_1_angle = 90` und
  `vsp_2_angle = 0`. Der Winkel beschreibt die Orientierung der Steuerachsen,
  nicht die Drehrichtung des Rotors oder die Lage der Rotormitte.
- **Servorichtung und Ausschlag:** Ordne die Servos der Längsachse und der
  Querachse (gestrichelter blauer Pfeil) des jeweiligen Antriebs zu. Läuft eine Achse falsch herum,
  ändere ihre `_reversed`-Einstellung, nicht den Einbauwinkel. Prüfe beide Achsen
  gemeinsam bei stromlosen Fahrtreglern und stelle `_ring_limit` so ein, dass
  die Mechanik auch bei diagonaler Ansteuerung nicht anschlägt.

## Navigationsmodi

Weise die Schalter im Reiter für Betriebsarten (`Modes`) des INAV Configurators zu. Schalte vor dem
Scharfschalten alle Navigationsmodi aus. Kalibriere Beschleunigungssensor und
Kompass vor dem Test. Alle drei Modi benötigen einen Kompass; der GPS-Kurs über
Grund ersetzt die Bugrichtung nicht. Aktiviere und konfiguriere GPS, bevor du
Positionshalten oder Wegpunktfahrt zuweist.

| Betriebsart in INAV | Verhalten mit zwei VSP |
| --- | --- |
| Bugrichtung halten (`NAV COURSE HOLD`) | Hält die aktuelle Bugrichtung. Nick und Roll bleiben manuell. Mit dem Gierknüppel kannst du drehen; beim Loslassen wird die neue Bugrichtung übernommen. |
| Position halten (`NAV POSHOLD`) | Speichert die aktuelle Position und korrigiert Abweichungen in der Horizontalen. Benötigt einen gültigen GPS-Empfang mit Positionslösung sowie eine gültige Positions- und Geschwindigkeitsschätzung. Kombiniere den Modus mit `NAV COURSE HOLD`, um auch die Bugrichtung zu halten. |
| Wegpunktfahrt (`NAV WP`) | Fährt eine geladene Mission aus einfachen `WAYPOINT`-Aktionen ab. Benötigt einen gültigen GPS-Empfang mit Positionslösung sowie eine gültige Positions- und Geschwindigkeitsschätzung. Höhenangaben werden ignoriert, andere Aktionstypen werden nicht unterstützt. Das Boot bremst an jedem Wegpunkt ab und stoppt am letzten. Es hält dort nicht automatisch die Position und kehrt nicht zum Startpunkt zurück. |

Für die Abstimmung stehen `vsp_nav_max_speed` (Standard: 80 cm/s),
`vsp_nav_max_throttle` (35 % des Gasbereichs) und `vsp_nav_heading_full_error`
(60 Grad) zur Verfügung. Steht einer dieser Werte auf null, ist die Navigation
deaktiviert. Der Gasknüppel bleibt eine zusätzliche Obergrenze; bei niedrigem Gas
stoppen beide Fahrtregler. Für Wegpunktmissionen gelten `nav_wp_radius` und
`nav_wp_max_safe_distance`.

Der Handbetrieb (`MANUAL`) gibt dem Piloten die Kontrolle zurück. Fällt ein benötigter Schätzwert
aus, wird eine Mission abgelehnt oder ist der letzte Wegpunkt erreicht, stoppen
beide Fahrtregler und die Servos fahren in Neutralstellung. Schalte alle
Navigationsschalter aus, bevor du einen Automatikmodus erneut wählst. Der
Befehl `status` zeigt den letzten Grund für den Navigationsstopp.

## NEXUS X / XR

Lasse UART1 unbelegt und stelle vor dem Speichern folgende Betriebsarten der Zeitgeber ein:

```text
timer_output_mode 0 MOTORS
timer_output_mode 1 SERVOS
timer_output_mode 2 SERVOS
timer_output_mode 3 MOTORS
```

Bei Standardbelegung der VSP-Servos gilt:

| Anschluss | Funktion |
| --- | --- |
| S1, S2 | VSP 1: Längsachse, Querachse |
| S3, TAIL | VSP 2: Längsachse, Querachse |
| ESC, AUX | Fahrtregler 1 und 2 |

UART1 verwendet die Anschlüsse AUX/SBUS. Nutze beim XR den eingebauten Empfänger
an UART5 oder verwende einen anderen freien Empfängeranschluss. Für die
Navigation ist ein externer Kompass nötig; der NEXUS X/XR hat keinen integrierten
Kompass. Prüfe Scharfschalten, Entschärfen, die Richtungen der Steuerknüppel,
Neutralstellungen und die Begrenzung der kombinierten Ausschläge bei stromlosen
Fahrtreglern. Prüfe, dass beim Ausfall des
Sendersignals alle vier Servos in Neutralstellung fahren. Prüfe danach den
Stoppimpuls der Fahrtregler bei unbelastetem Antrieb.
