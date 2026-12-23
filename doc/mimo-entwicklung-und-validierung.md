# Entwicklungs- und Validierungsprotokoll: ns3sionna-MIMO

Dieses Protokoll enthält den Entwicklungsplan der Phasen 0–5 mit den vorab
festgelegten Abnahmekriterien und Erfüllungsvermerken sowie alle datierten
Validierungsläufe. Der Text wurde am 19. November 2026 unverändert aus
`ns3sionna_mimo_model.md` übernommen (dort früher Abschnitte 3 und 7); nur
relative Links wurden an den neuen Speicherort angepasst. Die Abschnittsnummern
3 und 7.x bleiben erhalten, damit bestehende Verweise eindeutig bleiben.

Aussagen beschreiben den Stand zum jeweils genannten Datum. Der aktuelle
Modellvertrag steht im [Modelldokument](../ns3sionna_mimo_model.md); Verweise
auf die Abschnitte 4–6 und 9 beziehen sich auf dieses Dokument, Verweise auf
Abschnitt 5.19 auf den [Phase-5-Messvertrag](phase5-messvertrag.md).

## Korrekturen zu historischen Aussagen

- **Unterphase 4.6 und Abschnitt 7.10:** Der Goodputvergleich von
  `ns3_wifi_mumimo` (zum Beispiel 75,23 gegenüber 49,59 Mbit/s je
  Airtime-Sekunde) belegt nur den Airtime-Gewinn gleichzeitiger Übertragung.
  Die PHY-Wirkung der MU-Abstraktion war in diesem Beispiel durch die
  Kanalverdrahtung unwirksam, und Nutzlastfehler wurden nicht gezählt (Befund
  vom 19. November 2026, bestätigt und korrigiert in Teilphase 6.1,
  Abschnitt 7.20). Seit der Korrektur bleibt der Airtime-Gewinn nur für ZF und
  RZF mit aktueller CSI auf dem orthogonalen Kanal erhalten; korrelierter Kanal,
  gealterte CSI und fester Precoder führen zu hoher PER. Die numerischen
  Diagnosewerte des Adapters selbst sind
  davon nicht betroffen.
- **LDPC am Empfänger (bis 27. November 2026):** ns-3.40 rekonstruierte den
  Empfangs-TxVector einer HE-PPDU aus SIG-Feldern ohne Codierungsbit. Jede
  HE-PPDU wurde daher mit BCC-Tabellen bewertet, MCS 10 und 11 mit dem
  Yans-Ersatz, auch wenn der Sender LDPC verwendete. Das betrifft alle Läufe mit
  `ldpc=true`, insbesondere die SU-Performanzergebnisse mit dem Standard
  `LDPC=true` (Abschnitt 7.19). Läufe ohne LDPC und alle
  ExampleAsTest-Referenzen sind nicht betroffen (Abschnitt 7.23).
- **EESM-Betas:** Seit der allgemeinen BER-Abbildung (Modelldokument,
  Abschnitt 5.20) verlangen SU- und MU-Pfade ein Beta nur bei explizit
  gewähltem EESM. Ältere Aussagen, ohne Beta breche das Modell ab, gelten nur
  noch für diesen Modus.
- **Versionen:** Die aktuelle Umgebung pinnt Sionna und Sionna RT 2.2.0
  (Modelldokument, Abschnitt 2). Läufe bis Oktober 2026 verwendeten 2.0.1.

## 3. Entwicklungsplan

### Phase 0: Baseline und Messvertrag

1. Versionen und CPU-Ausführung reproduzierbar festhalten.
2. Bestehende SISO-Import-, Unit- und Beispieltests ausführen.
3. Einheiten, Antennenreihenfolge, CFR-Normalisierung und
   Subcarrier-Reihenfolge als Datenvertrag festlegen.

Abnahmekriterium: SISO-Verhalten bleibt unverändert und alle alten Tests laufen.

### Phase 1: Belastbares SU-MIMO-Minimalmodell

#### Unterphase 1.1: Numerischer Kern (implementiert)

- CFR-Tensor $H[k]$ mit expliziten Dimensionen $N_\mathrm{sc}\times N_\mathrm{rx}\times N_\mathrm{tx}$.
- Open-Loop Spatial Multiplexing, ein Stream je Sendeantenne.
- Gleiche Gesamtleistungsaufteilung über $N_s=N_\mathrm{tx}$ Streams.
- Perfekte CFR-Kenntnis am Empfänger und linearer MMSE-Detektor.
- Post-MMSE-SINR pro Subcarrier und Stream.
- Mutual-Information-basierte Kompression über Subcarrier.
- Analytische Unit-Tests für SISO, orthogonale 2x2-Kanäle und
  frequenzselektive Kanäle.

Abnahmekriterium: analytische Werte werden mit einer Toleranz von 1e-10
reproduziert.

#### Unterphase 1.2: MIMO-Datenvertrag Sionna -> ns-3 (implementiert)

- Antennendimensionen rückwärtskompatibel in message.proto ergänzen.
- Flache Reihenfolge sc/rx/tx verbindlich festlegen.
- Sionna-Arrays konfigurierbar machen und die CFR ohne Verlust der
  Antennendimensionen serialisieren.
- CacheEntry auf MimoChannelMatrix umstellen.
- Python-Shape-Tests und C++-Deserialisierungstests hinzufügen.

Abnahmekriterium: 1x1 ist binär/funktional kompatibel; synthetische 2x2-Werte
kommen indexgenau in ns-3 an.

#### Unterphase 1.3: 802.11ax-Link-Abstraktion (implementiert)

- Referenz-SNR aus Sendeleistung, Wideband-Verlust, Bandbreite,
  Rauschzahl und thermischem Rauschen berechnen.
- Effektive SINR mit einer explizit kalibrierbaren EESM-Abbildung je MCS
  bestimmen; ohne belegte Kalibrierung existieren bewusst keine Default-Betas.
- Vorhandene ns-3 ErrorRateModel-Schnittstellen soweit möglich wiederverwenden.
- SISO-Parität und AWGN-Kurven gegen ns-3 validieren.

Abnahmekriterium: PER-vs-SNR-Kurven sind monoton, reproduzierbar und im
SISO-Grenzfall deckungsgleich zur festgelegten Referenz. Alle Kriterien wurden
mit den in Abschnitt 7 beschriebenen automatischen Tests erfüllt.

#### Unterphase 1.4: WifiPhy-Integration und Beispiel (implementiert)

- Nur den schmalsten notwendigen Empfangspfad in SpectrumWifiPhy anbinden.
- NSS aus WifiTxVector verwenden und ungültige Antennenkonfigurationen früh
  ablehnen.
- Beispiel ns3_wifi_sumimo_minimal.cc mit 1x1/2x2-Vergleich anlegen.
- Durchsatz, PER, Stream-SINR und Kanalrang ausgeben.

Abnahmekriterium: 2x2 gewinnt auf gut konditionierten Kanälen und kollabiert
auf Rang-1-Kanälen nachvollziehbar gegen 1x1.
Die automatisierten Ergebnisse in Abschnitt 7 erfüllen dieses Kriterium.

### Phase 2: High-Level-API

Geplant ist ein SionnaMimoHelper, der mindestens folgende Aspekte gemeinsam
konfiguriert:

- Arraygeometrie: Zeilen, Spalten, Elementabstand und Polarisation
- Ausrichtung: Azimut, Elevation und Rollwinkel
- Betriebsart: SISO, SU-MIMO Spatial Multiplexing, SU-Beamforming, MU-MIMO
- Zahl der TX-/RX-Antennen, maximale NSS und Empfängertyp
- Kanalnormalisierung, Rauschzahl und Effective-SINR-Modell

Die API validiert Wi-Fi-, Sionna- und Abstraktionsparameter zentral, sodass
Beispiele keine internen Objekte manuell verdrahten müssen.

Phase 2 wird in drei Unterphasen nach API-Vertrag, interner Integration und
Benutzbarkeit getrennt. Damit bleiben API-Entscheidungen ohne Änderung des
PHY-Verhaltens prüfbar, während Kompatibilitäts- und End-to-End-Regressionen
den nachfolgenden Integrationsschritten eindeutig zugeordnet werden können.

#### Unterphase 2.1: API-Vertrag (implementiert)

- SionnaMimoHelper sowie Konfigurationstypen, dokumentierte Defaults und
  unterstützte Betriebsarten definieren.
- Arraygeometrie, knotenspezifische Ausrichtung, TX-/RX-Antennenzahlen,
  maximale NSS, Empfängertyp, Kanalnormalisierung, Rauschzahl und
  Effective-SINR-Modell in einem konsistenten Vertrag zusammenführen.
- Zentrale Validierung für vollständige, endliche und untereinander
  konsistente Parameter bereitstellen.
- In Phase 2 nur SISO und SU-MIMO Spatial Multiplexing als funktionale Modi
  unterstützen. Beamforming und MU-MIMO werden entweder noch nicht angeboten
  oder brechen, falls sie für API-Stabilität bereits repräsentiert werden,
  eindeutig als nicht unterstützt ab.
- Reine API-Unit-Tests für Defaults sowie gültige und ungültige
  Konfigurationen hinzufügen, ohne das bestehende PHY-Verhalten zu ändern.

Abnahmekriterium: Der API-Vertrag ist unabhängig von einer Simulation
testbar, rückwärtskompatible Defaults sind festgeschrieben und kein Modus aus
Phase 3 oder 4 erscheint fälschlich funktionsfähig.

#### Unterphase 2.2: Integration (implementiert)

- SionnaMimoHelper mit den vorhandenen Phase-1-Komponenten für Kanal,
  Link Budget, MMSE, EESM und SpectrumWifiPhy verbinden.
- Knotenbezogene Arraygeometrie und Ausrichtung über den Sionna-IPC- und
  Serverpfad anwenden.
- Antennenzahlen, maximale Spatial Streams, Rauschzahl, Empfängertyp,
  Normalisierung und Effective-SINR-Konfiguration konsistent an die
  beteiligten ns-3-Objekte weiterreichen.
- Den bisherigen SionnaHelper-Pfad und die globalen 1x1-Defaults unverändert
  nutzbar halten.
- Integrationstests ergänzen, welche manuelle Phase-1-Konfiguration und
  Helper-Konfiguration für 1x1 und 2x2 vergleichen.

Abnahmekriterium: Äquivalente manuelle und High-Level-Konfigurationen liefern
dieselben Phase-1-Ergebnisse; bestehende 1x1-Beispiele und Tests bleiben
unverändert erfolgreich.

#### Unterphase 2.3: Benutzbarkeit und Validierung (implementiert)

- Minimale 1x1- und 2x2-Beispiele ausschließlich über die High-Level-API
  anlegen.
- Integrationsnahe Negativtests für widersprüchliche Laufzeitparameter und
  Fehlerweitergabe vom Helper bis zum PHY ergänzen.
- End-to-End-Tests vom Helper über Sionna beziehungsweise den
  deterministischen Kanalpfad bis SpectrumWifiPhy ausführen.
- API, Defaults, unterstützte Modi, Fehlermeldungen und Migration von der
  manuellen Konfiguration dokumentieren.

Abnahmekriterium: Die 1x1-/2x2-Beispiele laufen ohne manuelle Verdrahtung
interner Objekte, ungültige Konfigurationen brechen früh und eindeutig ab und
Dokumentation sowie PDF beschreiben den abgeschlossenen Stand von Phase 2.
Die helperbasierten End-to-End- und Laufzeit-Negativtests in Abschnitt 7
erfüllen dieses Kriterium.

### Phase 3: SU-MIMO mit Precoding und Beamforming

Sionna liefert weiterhin ausschließlich die komplexe CFR $H[k]$. Auswahl und
Anwendung des Precoding $W[k]$, Streamauswahl, Leistungsaufteilung und
CSI-Zeitbezug bleiben vollständig in ns-3. Die bestehende skalare Grenze zu
SpectrumWifiPhy bleibt erhalten: Erst nach der matrixwertigen Kanal-,
Precoding- und Detektorberechnung wird auf eine Effective-SINR beziehungsweise
äquivalente Empfangs-PSD komprimiert.

Phase 3 ist inhaltlich größer als Phase 1 oder Phase 2 jeweils für sich: Sie
erweitert gleichzeitig Datenvertrag, numerischen Kern, High-Level-API und
PHY-Integration und führt zusätzlich rückgemeldete sowie zeitabhängige CSI
ein. Die folgenden fünf Unterphasen beschreiben deshalb vertikale,
abnehmbare Funktionen; die einzelnen Aufzählungspunkte bleiben interne
Implementierungsschritte. Unterphasen 3.1 bis 3.3 bilden den idealen
Perfect-CSI-Kern, Unterphase 3.4 ist der eigene Realismus- und
Standardisierungsblock und Unterphase 3.5 schließt die Phase end-to-end ab.

#### Unterphase 3.1: Festes Precoding als vollständige Grundlage (implementiert)

- Einen dimensionssicheren Vertrag für
  $W[k]\in\mathbb{C}^{N_\mathrm{tx}\times N_s}$ mit verbindlicher sc/tx/stream-Reihenfolge
  definieren; frequenzflache Matrizen werden explizit auf alle Subcarrier
  abgebildet.
- Das Signalmodell auf
  $y[k]=\sqrt{P/N_s}\,H[k]W[k]x[k]+n[k]$ verallgemeinern und den bestehenden
  MMSE-Kern auf den effektiven Kanal $H_\mathrm{eff}[k]=H[k]W[k]$ anwenden.
- $N_s$ unabhängig von $N_\mathrm{tx}$ im Bereich $1\leq N_s\leq\min(N_\mathrm{tx},N_\mathrm{rx})$ führen.
- Die Leistungsnormierung $\Vert W[k]\Vert_F^2=N_s$ festlegen, sodass $P$ weiterhin die
  gesamte Sendeleistung bezeichnet und kein unbeabsichtigter Precoding-Gewinn
  entsteht.
- Analytische Tests für SISO, Identitäts-Precoding, Streamauswahl,
  komplexwertige feste Matrizen und Dimensions-/Normierungsfehler ergänzen.

Numerisches Zwischenkriterium: $W[k]=I$ reproduziert den Phase-1-Kern
innerhalb 1e-10;
synthetische $H[k]W[k]$-Referenzen liefern indexgenau dieselben
Post-MMSE-SINRs und die Gesamtleistung bleibt invariant.

Integrationsschritte innerhalb derselben Unterphase:

- Benutzergegebenes frequenzflaches und frequenzselektives $W[k]$ durch
  SionnaMimoHelper, Link-Abstraktion und SpectrumWifiPhy-Adapter führen.
- WifiTxVector::GetNss an die Spaltenzahl von $W[k]$ statt weiterhin zwingend
  an $N_\mathrm{tx}$ koppeln und $N_s < N_\mathrm{tx}$ erstmals kontrolliert zulassen.
- Subcarrierzahl, Antennenmaße, NSS, endliche Koeffizienten und
  Leistungsnormierung vor jeder Zustandsänderung zentral validieren.
- Ohne explizites Precoding den bisherigen SISO-/Open-Loop-Pfad byte- und
  funktional kompatibel halten.
- API-, Adapter- und End-to-End-Tests für 1x1, 2x2-Identität sowie
  $N_\mathrm{tx}=2$, $N_\mathrm{rx}=2$, $N_s=1$ ergänzen.

Abnahmekriterium: Manuell und über SionnaMimoHelper konfiguriertes festes
$W[k]$ liefern dieselben SINR-, EESM- und PER-Ergebnisse; alle Phase-2-Tests
bleiben unverändert erfolgreich. Die analytischen, Adapter- und
SpectrumWifiPhy-End-to-End-Ergebnisse in Abschnitt 7 erfüllen dieses
Kriterium.

#### Unterphase 3.2: Ein-Stream-MRT/MRC (implementiert)

- MRT für den eindeutig definierten MISO-Fall $N_\mathrm{rx}=1$ aus perfekter CFR
  berechnen und auf Einheitsnorm normieren.
- Für $N_\mathrm{tx}=1$ die bestehende Ein-Stream-MMSE-Lösung als äquivalente
  MRC-Kombination ausweisen und validieren.
- Den allgemeinen Fall $N_\mathrm{tx}>1$ und $N_\mathrm{rx}>1$ nicht mehrdeutig als MRT/MRC
  bezeichnen; dessen optimale Ein-Stream-Lösung gehört zur SVD-Unterphase.
- Analytische MISO-/SIMO-Kanäle, gemeinsame Phasendrehung, Nullkanal und
  erwarteten Arraygewinn testen.

Abnahmekriterium: MRT/MRC erreicht auf analytischen Ein-Stream-Kanälen die
Post-Combining-SNR $\rho\Vert h\Vert_2^2$, bleibt leistungsnormalisiert und fällt im
1x1-Grenzfall exakt auf das bestehende Ergebnis zurück. Der analytische
MRT-/MRC-Test in Abschnitt 7 erfüllt dieses Kriterium einschließlich
Phaseninvarianz und eindeutiger Ablehnung der Null- und allgemeinen
MIMO-Fälle.

#### Unterphase 3.3: SVD-Precoding und Leistungsallokation (implementiert)

- Pro Subcarrier $H[k]=U[k]\Sigma[k]V^H[k]$ zerlegen und die $N_s$ stärksten
  rechten Singulärvektoren bei zunächst gleicher Streamleistung als $W[k]$
  verwenden.
- $N_s$ explizit wählen und gegen Antennenzahlen sowie einen dokumentierten
  numerischen Rangschwellwert validieren.
- Sortierung, Vorzeichen-/Phasenkonvention und Verhalten bei gleichen
  Singularwerten deterministisch festlegen.
- Diagonale, unitär gedrehte, frequenzselektive und rangdefiziente
  Referenzkanäle gegen analytische Eigenmode-SINRs testen.

Zwischenkriterium für SVD und Streamauswahl: Die Eigenmode-SINRs stimmen
innerhalb 1e-10 mit
den Singularwertreferenzen überein; Rangverlust wird durch eine explizite
Streamwahl behandelt und nicht durch versteckte Regularisierung kaschiert.

Optionale Leistungsallokation innerhalb derselben Unterphase:

- Gleiche Leistung als reproduzierbaren Standard beibehalten und
  Wasserfüllung als explizit auswählbare Forschungsoption ergänzen.
- Den Umfang zunächst auf räumliche SVD-Moden je Subcarrier begrenzen, damit
  spektrale Maske und Gesamtleistung pro Subcarrier unverändert bleiben.
- Rauschleistung, Referenz-SNR, aktive Moden und die Summe der zugewiesenen
  Leistung vollständig ausgeben und validieren.
- Analytische Zwei-Moden-Fälle unterhalb und oberhalb der Aktivierungsschwelle
  sowie Leistungserhaltung und KKT-Bedingungen testen.

Abnahmekriterium der optionalen Erweiterung: Die Leistungsanteile sind
endlich, nicht negativ und
summieren sich exakt zur vorgegebenen Gesamtleistung; Wasserfüllung erreicht
auf den Referenzkanälen mindestens die ideale Rate der geprüften
Gleichleistungsreferenz, ohne Sendeleistung zu erzeugen.

#### Unterphase 3.4: Quantisierte Rückmeldung und veraltete CSI (implementiert)

- Vor der Implementierung das konkret unterstützte HE-/EHT-Feedbackformat,
  Winkel-/Codebookdarstellung, Bitbreiten und Rekonstruktionsreihenfolge
  verbindlich dokumentieren; nicht unterstützte Standardvarianten klar
  abgrenzen.
- Ideales SVD-Precoding, Quantisierung und Rekonstruktion als getrennte,
  einzeln testbare Schritte modellieren.
- Quantisiertes $W[k]$ erneut leistungsnormalisieren und Feedbackumfang sowie
  Quantisierungsfehler als Diagnosegrößen bereitstellen.
- Bekannte Vektoren, Grenzwinkel, minimale/maximale Quantisierung und den
  unquantisierten Grenzfall testen.

Zwischenkriterium für die Quantisierung: Bitgenaue Referenzvektoren werden
deterministisch
rekonstruiert, die Precoder bleiben leistungsnormalisiert und feinere
Quantisierung verschlechtert die Referenzmetrik auf den Testkanälen nicht.

CSI-Alterung innerhalb derselben Unterphase:

- Die zur Precoderwahl verwendete Schätzung
  $\hat{H}[k,t_\mathrm{csi}]$ strikt von der bei der Paketübertragung wirksamen
  CFR $H[k,t_\mathrm{tx}]$ trennen.
- CSI-Alter, Aktualisierungsintervall und Feedbackverzögerung explizit und
  reproduzierbar konfigurieren; perfektes aktuelles CSI bleibt der
  Nullalter-Grenzfall.
- Richtung, Arraykonfiguration, Precodingmodus und CSI-Zeitstempel in Cache-
  beziehungsweise Zustandsidentität berücksichtigen.
- Statische Kanäle, kontrollierte Phasen-/Subraumrotationen und wiederholte
  Läufe mit identischen Seeds testen.

Abnahmekriterium: CSI-Alter null reproduziert das ideale Precoding exakt;
kontrolliert veraltete Schätzungen werden nachweislich nur zur Wahl von W
verwendet, während SINR und PER stets mit dem aktuellen H berechnet werden.
Die bitgenauen Quantisierungs-, Leistungs-, Timing-, Subraum-, SINR- und
PER-Regressionen in Abschnitt 7 erfüllen dieses Kriterium für den in
Abschnitt 5.12 abgegrenzten SU-Feedbackumfang.

#### Unterphase 3.5: Benutzbarkeit und Phasenvalidierung (implementiert)

- SionnaMimoHelper erst nach erfolgreicher Implementierung die jeweiligen
  Beamforming-/Precodingmodi als unterstützt melden lassen.
- Das Beispiel ns3_wifi_sumimo_precoding.cc anlegen und Open-Loop, festes
  Precoding, MRT sowie SVD bei gleicher Gesamtleistung vergleichen;
  Wasserfüllung, Quantisierung und CSI-Alter werden als explizite Optionen
  zugeschaltet.
- Durchsatz, PER, Stream-SINR, Kanalrang, Precodingnorm, Leistungsanteile und
  CSI-Alter maschinenlesbar ausgeben.
- Negative Konfigurationstests und vollständige CPU-End-to-End-Regressionen
  ergänzen sowie API-Migration und Modellgrenzen dokumentieren.

Abnahmekriterium: Die Beispiele benötigen keine manuelle Verdrahtung interner
Objekte, analytisch überlegene Precoder zeigen den erwarteten Gewinn ohne
zusätzliche Sendeleistung, ungültige Konfigurationen brechen früh ab und alle
Phase-1-/2-Regressionen bleiben erfolgreich.

Dieses Kriterium ist erfüllt: Der Helper meldet SU_BEAMFORMING erst mit dieser
Integration als unterstützt, das neue Vergleichsbeispiel verwendet nur die
öffentliche High-Level-Konfiguration und SelectPrecoding, alle vier Modi
halten dieselbe Gesamtleistungsdefinition ein, ungültige Kombinationen
brechen vor Zustandsänderungen ab und die CPU-Regressionen in Abschnitt 7
decken die alten sowie die neuen Pfade ab.

### Phase 4: MU-MIMO

Sionna liefert auch in Phase 4 ausschließlich gerichtete komplexe CFRs
\(H_u[k]\) für die einzelnen Verbindungen. Gemeinsame Nutzerwahl, Precoding,
Leistungsaufteilung, Inter-User-Interferenz, Scheduling, Empfängermodell und
PER-Abbildung bleiben vollständig in ns-3. Eine MU-Übertragung darf nur
Kanäle aus einem konsistenten gemeinsamen Zeitschnappschuss verwenden.

Phase 4 ist größer als die vorherigen Einzelphasen. Insbesondere sind
Downlink und Uplink nicht symmetrisch: Im Downlink sendet ein AP mit einem
gemeinsamen Precoder, während im Uplink mehrere unabhängige Sender am AP
gemeinsam detektiert werden. Die Phase wird daher in acht vertikale
Unterphasen geteilt. Die Unterphasen 4.1 bis 4.6 liefern zuerst einen
vollständig nutzbaren Downlink-MU-MIMO-Pfad; 4.7 und 4.8 ergänzen danach den
Uplink, ohne den Abschluss des Downlink-Pfads zu blockieren.

#### Unterphase 4.1: Mehrnutzer-Kanalschnappschuss und Identität (implementiert)

- Einen dimensionssicheren Vertrag für gerichtete CFRs
  \(\{H_u[k]\}_{u=1}^{U}\) mit stabiler Nutzer-ID, Sender, Empfänger,
  Richtung und gemeinsamem CSI-Zeitstempel definieren.
- Subcarrierzahl, Frequenzraster, Normalisierung und die Trennung zwischen
  CFR und skalarem Wideband-Pfadverlust über alle Nutzer konsistent halten.
- Unterschiedliche Empfangsarraygeometrien und Antennenzahlen je Nutzer
  repräsentieren; die bisherige gemeinsame RX-Geometrie darf nicht
  stillschweigend auf alle Stationen übertragen werden.
- Vorhandene gebündelte Sionna-Anfragen und Cachepfade soweit möglich
  wiederverwenden und gemischte Zeitstempel, doppelte Nutzer, inkonsistente
  Dimensionen oder Richtungen vor jeder Zustandsänderung ablehnen.
- Python- und C++-Vertragstests für Nutzerreihenfolge, Serialisierung,
  Tensorindizes, heterogene RX-Dimensionen und Zeitidentität ergänzen.

Abnahmekriterium: Synthetische Mehrnutzer-CFRs kommen unabhängig von ihrer
Eingabereihenfolge nutzer- und indexgenau in ns-3 an; jeder inkonsistente
Schnappschuss wird früh abgelehnt und alle bisherigen SU-Verträge bleiben
unverändert erfolgreich.

Dieses Kriterium ist erfüllt: Die vorhandene `ChannelState`-/`RxNodeInfo`-
Bündelung trägt eine additive `UserChannelIdentity`; Python und C++ prüfen den
gesamten Schnappschuss vor Verwendung, C++ sortiert nach stabiler Nutzer-ID
und der Cache übernimmt erst danach alle Links gemeinsam. Die neuen
synthetischen Verträge decken heterogene RX-Arrays ab. Sämtliche Phase-1- bis
Phase-3-SU-Regressionen bleiben bestanden; Unterphase 4.2 wurde nicht
vorweggenommen.

#### Unterphase 4.2: Festes Downlink-MU-Precoding und Interferenzmodell (implementiert)

- Einen festen gemeinsamen Precoder

  \[
    W[k] = \left[W_1[k],\ldots,W_U[k]\right]
  \]

  mit expliziter Zuordnung seiner Spalten zu Nutzer und Stream definieren.
- Die Phase-3-Leistungskonvention auf die Gesamtzahl
  \(N_{s,\mathrm{ges}}\) aller gleichzeitig gesendeten Streams erweitern:
  \(\Vert W[k]\Vert_F^2=N_{s,\mathrm{ges}}\), sodass \(P\) weiterhin die
  gesamte AP-Sendeleistung bezeichnet. Jede abweichende Nutzer- oder
  Streamgewichtung muss explizit sein und in Summe dieselbe Gesamtleistung
  erhalten.
- Für jeden Nutzer gewünschten Anteil und Inter-User-Interferenz getrennt
  berechnen:

  \[
    y_u[k] = H_u[k]W_u[k]x_u[k]
      + \sum_{v\ne u} H_u[k]W_v[k]x_v[k] + n_u[k].
  \]

- Den bestehenden linearen Empfänger mit der vollständigen
  Interferenzkovarianz auswerten und gewünschte Leistung,
  Interferenzleistung sowie Post-Processing-SINR je Nutzer, Subcarrier und
  Stream ausgeben.
- EESM und PER anschließend separat mit dem MCS und der Paketgröße des
  jeweiligen Nutzers bestimmen.

Abnahmekriterium: Ein einzelner Nutzer reproduziert Phase 3 innerhalb
\(10^{-10}\); orthogonale Nutzer erzeugen keine Inter-User-Interferenz,
korrelierte Referenzkanäle liefern die analytische Interferenz und die
Gesamtsendeleistung bleibt invariant.

Dieses Kriterium ist erfüllt: `DlMuMimoPrecodingMatrix` ordnet jede
Spalte des unveränderten Phase-3-Precoders explizit einem Nutzer und lokalen
Stream zu. `DlMuMimoLinkModel` wertet die vollständige Empfangskovarianz
aus und weist gewünschte Leistung, Inter-User-Interferenz und SINR getrennt
aus. `HeDlMuMimoLinkAbstraction` wendet den bestehenden EESM- und
ErrorRateModel-Vertrag anschließend nutzerweise an. Analytische native Tests
erfüllen alle vier Invarianten; Unterphase 4.3 wurde nicht vorweggenommen.

#### Unterphase 4.3: Ideales Downlink-ZF und regularisiertes ZF (implementiert)

- Zunächst den eindeutigen Minimalfall mit einem Stream je Nutzer und
  perfekter gleichzeitiger CSI implementieren.
- ZF aus dem gestapelten Mehrnutzerkanal und RZF mit explizit
  konfigurierbarem Regularisierungsparameter berechnen; es gibt keinen
  versteckten Regularisierungsdefault.
- Rangschwelle, Nutzerreihenfolge, Pseudoinverse und deterministische
  Behandlung gleicher beziehungsweise nahezu gleicher Singulärwerte
  dokumentieren.
- Den gemeinsamen Precoder nach jeder Auswahl auf die Konvention aus
  Unterphase 4.2 normalisieren und überlastete oder rangdefiziente
  Nutzergruppen eindeutig ablehnen beziehungsweise als nicht planbar melden.
- Orthogonale, korrelierte, überlastete und rangdefiziente analytische
  Referenzkanäle testen.

Abnahmekriterium: ZF unterdrückt auf vollrangigen Referenzkanälen die
Inter-User-Interferenz innerhalb der numerischen Toleranz; RZF bleibt auf
schlecht konditionierten Kanälen endlich, deterministisch und
leistungsnormalisiert. Mehrere Streams je Nutzer werden erst nach einem
explizit dokumentierten Blockdiagonalisierungs- oder gemeinsamen
Transceiververtrag freigeschaltet und bis dahin klar abgelehnt.

Dieses Kriterium ist erfüllt: `DlMuMimoPrecodingMatrix::ZeroForcing` bildet
die Moore-Penrose-Pseudoinverse des nach stabiler Nutzer-ID gestapelten
Einantennenkanals; `RegularizedZeroForcing` verwendet ausschließlich das
explizit übergebene positive RZF-$\alpha$. Beide Fabriken prüfen den
vollständigen Phase-4.1-Snapshot und die Ein-Stream-Zuordnung vor Konstruktion,
lehnen Überlast und Rangverlust ab und skalieren erst das fertige Ergebnis auf
die Phase-4.2-Gesamtleistung. Die schnellen nativen Referenzfälle in
Abschnitt 7.5 erfüllen das Abnahmekriterium.

#### Unterphase 4.4: HE-Downlink-MU-PHY-Integration (korrigiert und validiert)

- Den gemeinsamen MU-Zustand in den schmalsten geeigneten
  SpectrumWifiPhy-Pfad für `WIFI_PREAMBLE_HE_MU` einkoppeln.
- Die vorhandenen STA-ID-, RU-, MCS- und NSS-Angaben aus
  `WifiTxVector::HeMuUserInfoMap` verwenden, anstatt parallele
  Wi-Fi-Metadaten im Sionna-Modul einzuführen.
- Inter-User-Interferenz nur zwischen räumlich gemultiplexten Nutzern
  innerhalb derselben RU berücksichtigen; verschiedene RUs bleiben
  orthogonal.
- Für jeden Empfänger erst nach der matrixwertigen MU-Berechnung auf dessen
  skalare äquivalente Empfangs-PSD komprimieren. Pfadverlust, AP-Sendeleistung,
  Rauschen und Empfangsgewinn dürfen dabei jeweils genau einmal eingehen.
- Positive und negative Adaptertests für Nutzer-/STA-ID-Zuordnung, RU, NSS,
  Antennendimensionen und unbekannte Empfänger ergänzen.

Abnahmekriterium: Ein echter HE-DL-MU-PPDU liefert je adressiertem Empfänger
die analytisch erwartete SINR und PER; nicht adressierte oder inkonsistente
Empfänger verändern keinen MU-Zustand. Der bestehende SU-Pfad bleibt
bit- und funktionskompatibel. EHT bleibt bis zu einer expliziten
EHT-Link-/PER-Abstraktion als nicht unterstützt gekennzeichnet.

Die erste Implementierung vom 3. September prüfte die direkte
PPDU-/Adapterverdrahtung. Der Review vom 5. September zeigte Fehler in der
RU-Frequenzauswahl, RU-Leistungsnormierung, gemeinsamen Präambel und Behandlung
mithörender Stationen. Die Korrektur ergänzt explizite belegte Tonindizes,
gruppenweise Leistungsnormierung und getrennte Nicht-HE-/Nutzdatenpfade.
Die neuen numerischen und echten Kanal-/PHY-Empfangstests sowie der tatsächliche
Validierungsstand stehen in Abschnitt 7.9. Der genaue Arbeitsplan steht in
`doc/mu-mimo-4.4-improvement-plan-2026-09-07.md`.

#### Unterphase 4.5: Laufzeit-CSI und Scheduler-Schnittstelle (implementiert)

- Einen gerichteten, zeitgestempelten CSI- und Precoderzustand pro AP,
  Nutzergruppe, RU und Übertragungsrichtung verwalten; veraltete oder für eine
  andere Gruppe erzeugte Zustände dürfen nicht wiederverwendet werden.
- An die vorhandene ns-3-`MultiUserScheduler`-Schnittstelle anbinden und
  zunächst deterministische Nutzergruppen sowie RU-/NSS-Zuordnungen
  unterstützen.
- Danach eine explizit auswählbare korrelationsbasierte Gruppierung ergänzen,
  welche unbelegbare Gruppen verwirft und ihre Auswahlmetrik ausgibt.
- CSI-Aktualisierungsintervall, Feedbackverzögerung und den tatsächlichen
  Sendezeitpunkt aus Phase 3 übernehmen. Quantisierte MU-Rückmeldung erhält
  einen eigenen Vertrag; ein rekonstruierter SU-Precoder darf nicht
  stillschweigend als vollständige MU-Kanalschätzung behandelt werden.
- Wiederholte Läufe mit identischen Seeds sowie kontrollierte Änderungen von
  Nutzerreihenfolge, Korrelation und CSI-Alter testen.

Abnahmekriterium: Scheduler und PHY verwenden nachweislich denselben
gerichteten Kanalschnappschuss; unpassende oder veraltete Zustände werden
erkannt und identische Eingaben erzeugen exakt dieselbe Nutzergruppe,
RU-/NSS-Zuordnung und denselben Precoder.

Dieses Kriterium ist erfüllt: DlMuMimoRuntime übernimmt Kandidaten und
RU-/NSS-Metadaten direkt aus MultiUserScheduler::DlMuInfo, bindet STA-IDs
explizit an stabile Kanalnutzer und liefert eine deterministische feste oder
korrelationsbasierte Gruppenauswahl. Erst wenn der Scheduler genau diese
Auswahl für denselben Sendezeitpunkt ausgibt, installiert Install den
unveränderten Snapshot und ZF-/RZF-Precoder im Phase-4.4-Adapter. Falsche,
veraltete, anders gerichtete oder nicht unterstützte Zustände werden vor
jeder Änderung abgelehnt. Unterphase 4.6 verwendet den getrennten Übertragungsschnappschuss und ersetzt den CSI-Zustand dabei nicht.

#### Unterphase 4.6: Downlink-Benutzbarkeit und Phasenvalidierung (implementiert)

- `SionnaMimoHelper` den Modus `MU_MIMO` erst nach erfolgreicher
  End-to-End-Integration als unterstützt melden lassen.
- Das Beispiel `ns3_wifi_mumimo.cc` anlegen und SU-Round-Robin, festes
  MU-Precoding, MU-ZF und MU-RZF bei gleicher Gesamtleistung und vergleichbarer
  Sendezeit gegenüberstellen.
- Orthogonale und stark korrelierte Nutzergruppen sowie aktuelles und
  veraltetes CSI vergleichen.
- Pro Nutzer Durchsatz, PER, Stream-SINR, gewünschte Leistung,
  Inter-User-Interferenz, RU, NSS und CSI-Alter sowie für die Gruppe Rang,
  Precodingnorm, Gesamtleistung und Fairness maschinenlesbar ausgeben.
- Vollständige CPU-End-to-End- und Negativtests sowie alle Regressionen der
  Phasen 1 bis 3 ausführen.

Abnahmekriterium: MU-ZF erzielt bei ausreichend unkorrelierten Nutzern den
erwarteten gleichzeitigen Übertragungsgewinn gegenüber SU-Round-Robin, ohne
zusätzliche AP-Sendeleistung zu erzeugen; bei hoher Korrelation verschlechtert
sich das Ergebnis nachvollziehbar oder die Gruppe wird abgelehnt. Beispiele
benötigen keine manuelle Verdrahtung interner Objekte.

Dieses Kriterium ist erfüllt: `InstallDownlink` übernimmt einen AP, stabile
Nutzerbindungen, Spectrumadapter und einen zeitabhängigen Snapshotanbieter in
ein AP-eigenes `MultiUserScheduler`-Objekt. Die Installation verlangt zwei bis
acht AP-Sendeantennen, eine Empfangsantenne und NSS eins je Station, eine
explizite MU-Laufzeitkonfiguration sowie ein EESM-Beta für den verwendeten MCS.
Am tatsächlichen `PhyTxPsduBegin`-Zeitpunkt wählt sie CSI erneut, behält die
ausgegebene Gruppe bei und installiert den physischen Downlink-Snapshot getrennt
vom CSI-Snapshot. Der Adapter verwendet damit auch für SU-Empfang und
Mithörer die gerichtete Übertragungs-CFR.

Das CPU-Beispiel verwendet einen Zweiantennen-AP und zwei Einantennen-HE-
Stationen auf Kanal 36 mit 20 MHz, 800 ns GI, 7 dB Rauschzahl, 0 dBm AP-Leistung,
MCS 5, statischem ARP sowie einem MPDU je Nutzer und PPDU. Sein
frequenzflacher Kanal lautet

\[
 h_1(t)=[1,e^{j\theta(t)}],\qquad
 h_2(t)=[1,e^{j(\theta(t)+\phi)}],\qquad
 \theta(t)=2\pi f t .
\]

Dabei sind \(\phi=\pi\) und \(\phi=0{,}2\) die orthogonale und korrelierte
Variante; \(f=25\,\mathrm{Hz}\). Aktuelles CSI verwendet Nullintervall und
Nullverzögerung, altes CSI 5 ms und 2 ms. Der Verifikationslauf mit
`--eesmBetaLinear=2 --rzfAlpha=0.25 --verify=1` bestätigt die konstante
AP-Leistung von 0,001 W, zwei adressierte Nutzer pro HE-MU-PPDU, endliches
normalisiertes RZF, nichtverschwindende Alterungsinterferenz und den erwarteten
ZF-Unterschied: orthogonales aktuelles ZF erreicht 75,226685740 Mbit/s je
Airtime-Sekunde gegenüber 49,586776860 für SU-MRT. Die Ausgabe trennt
tatsächliche PHY-Drops und empirische PER von der numerischen EESM/PER-Prognose.

#### Unterphase 4.7: Uplink-MU-Numerikkern (implementiert)

- Das Uplink-Signalmodell

  \[
    y[k] = \sum_{u=1}^{U} H_u[k]x_u[k] + n[k]
  \]

  mit getrennten Nutzer-Sendeleistungen, Pfadverlusten und Streamzuordnungen
  definieren.
- Zunächst ideale Zeit- und Frequenzsynchronisation sowie einen Stream je
  Nutzer annehmen und diese Grenze ausdrücklich dokumentieren.
- Gemeinsame ZF- und lineare MMSE-Detektion am AP implementieren und
  Post-Processing-SINR, Inter-User-Interferenz und PER je Nutzer bestimmen.
- Nah-Fern-Fälle, orthogonale Nutzer, Rangverlust, unterschiedliche
  Sendeleistungen und den Einzelnutzer-Grenzfall analytisch testen.

Abnahmekriterium: Der Einzelnutzerfall reproduziert die vorhandene
SU-Empfangsabstraktion; analytische Mehrnutzerkanäle und Nah-Fern-Fälle
liefern die erwarteten ZF-/MMSE-SINRs, ohne Nutzerleistungen zu vermischen.

Dieses Kriterium ist erfüllt: `UlMuMimoLinkModel` stapelt die gerichteten
Ein-Stream-Uplinkkanäle am gemeinsamen AP, hält jede Nutzer-SNR getrennt und
liefert für ZF beziehungsweise lineares MMSE gewünschte Leistung,
Inter-User-Interferenz, verstärkte Rauschleistung und SINR je Subcarrier.
`HeUlMuMimoLinkAbstraction` verwendet danach nutzerweise den vorhandenen
EESM-/ErrorRateModel-Vertrag. Der Einzelnutzer-, Orthogonal-, Rangverlust- und
Nah-Fern-Fall stimmen mit den analytischen Referenzen überein. HE-TB-/Trigger-
und Gleichzeitigkeitseinbindung bleiben ausschließlich Unterphase 4.8.

#### Unterphase 4.8: Uplink-PHY-Integration und Gesamtabschluss (implementiert)

- Den Uplink-Kern an koordinierte HE-TB-/UL-MU-Übertragungen, Triggerrahmen,
  STA-ID-, RU- und MCS-Zuordnungen anbinden.
- Sicherstellen, dass nur tatsächlich gleichzeitig empfangene Nutzer in
  denselben Detektionszustand eingehen; fehlende, verspätete oder
  inkonsistent konfigurierte Teilnehmer werden explizit behandelt.
- Das Phasenbeispiel um UL-MU gegenüber sequenziellen SU-Übertragungen
  erweitern und die ideale Synchronisationsannahme in der Ausgabe sichtbar
  machen.
- Alle API-, Numerik-, PHY-, Scheduler-, CPU-End-to-End- und Legacytests
  ausführen sowie Dokumentation und PDF abschließend aktualisieren.

Abnahmekriterium: Eine koordinierte UL-MU-Gruppe liefert pro Nutzer
reproduzierbare SINR-, PER- und Durchsatzwerte; der erwartete
Gleichzeitigkeitsgewinn sowie Nah-Fern- und Rangverlusteffekte sind sichtbar,
und alle Phase-1- bis Phase-3-Regressionen bleiben erfolgreich.

Dieses Kriterium ist erfüllt: `HeUlMuMimoPhyAdapter` validiert einen
HE-Basic-Trigger gemeinsam mit den tatsächlich am AP beobachteten
`HePpdu`-Objekten. Stabile Nutzer-, STA- und Senderbindungen sowie Trigger-UID,
HE-TB-Präambel, PPDU-Dauer, NSS, MCS-Beta und AP-Antennendimension werden vor
der Rechnung geprüft. Nur PPDUs mit exakt dem expliziten gemeinsamen
Empfangsintervall werden nach RU gruppiert; verschiedene RUs bleiben
orthogonal. Fehlende und nicht gleichzeitige STA-IDs werden getrennt im
Ergebnis ausgewiesen. Das erweiterte CPU-Beispiel vergleicht dieselben
orthogonalen Nutzer sequenziell und gleichzeitig, kennzeichnet die ideale
Synchronisation maschinenlesbar und zeigt außerdem Nah-Fern- sowie
Rangverlustverhalten.

### Phase 5: Kalibrierung, Skalierung und Reproduzierbarkeit

Der ursprüngliche Umfang bleibt: PER gegen unabhängige Link-Level-Daten
kalibrieren; Abstand, Orientierung, CSI-Alter und RT-Samplebudget untersuchen;
Cache-/IPC-Speicherbedarf messen; Seeds, Ergebnisformate und CPU/GPU-CI absichern.
Methoden stehen in 5.19, Ergebnisse und Grenzen in 7.13, Befehle in Abschnitt 9.

5.1 liefert einen validierten HE-MCS-0/BCC/32-Byte/1x1-Piloten.
5.2.1–5.2.5 liefern CPU-Studien für 2x2-Kanäle, Samplekonvergenz, lokale
Cache-/IPC-Skalierung, getrennte Arrayabstände und analytische CSI-Alterung.
Phase 5 ist im vereinbarten Umfang abgeschlossen; die R6-Abnahme steht in Abschnitt 7.17.

Die bisherigen R1–R6 werden als jeweils **eine** Unterphase mit festen
Abnahmekriterien behandelt. Ihr verbleibender Stand ist:

| Paket | Vorhanden | Noch unbelegt/offen |
| --- | --- | --- |
| R1: Reproduzierbarkeit | native Seed/Run/Streams, portable Bundles, Lock-/Systemchecks und Reproduktion abgenommen | Container/Docker außerhalb des Umfangs |
| R2: Kalibrierung | Pilotprofil mit Laufzeitvertrag, tatsächlicher HE-SU-/PSDU-Anwendung und Negativtests | weitere Profile und Aggregation außerhalb dieser Abnahme |
| R3: Speicherung | Cachebudgets, Kopiereigentum, Zeit-/Link-/Tiefensweeps, begrenzte Historien und Stagingpool abgenommen | RT-/CIR-/Protobuf-Pools und RSS außerhalb des Umfangs |
| R4: Live-Skalierung | reale CPU-Server-/HE-SU-PHY-Messung, 42 Prozesspaare und Speicherbeobachtungen abgenommen | MU-/MAC-, GPU- und universelle Leistungsgrenzen außerhalb des Umfangs |
| R5: Physikalische Alterung | getrennte Bewegungs-/Doppler-Sounding-/Sendekanäle und CPU-Abnahme abgeschlossen | automatische Abläufe, zusätzliche Szenen und breitere Statistik außerhalb des Umfangs |
| R6: Backendabschluss | CPU-/RTX-3060-Vergleich bestanden; vom Anwender abgeschlossen | separate CUDA-CI-Ausführung nicht nachgewiesen |

R1 wird als eine vollständige Unterphase im vorhandenen nativen Conda-CPU-
Environment umgesetzt; Container/Docker gehören nicht zum Umfang. Feste Abnahme:
versionierte Seed-/Run-/Streamzuordnung mit Reproduzierbarkeits- und Isolationstests;
verschobene Bundles mit Konfigurationen, benötigten Eingängen, Ergebnissen und
prüfbaren Hashes; Reproduktion eines kleinen RT-/Native-Beispiels; Prüfung des
bestehenden Python-Locks und dokumentierter Systemabhängigkeiten; etablierte
CPU-Regressionen sequenziell. Historische Messhashes und R2 bleiben unverändert.
Resume, neue wissenschaftliche Studien und GPU-Abnahme gehören nicht zu R1.

Die verbleibende R3-Arbeit wurde als eine vollständige Unterphase abgeschlossen: begrenzte knotenbezogene
Mobilitätshistorien mit Wiederverwendung ihrer Arrays, historiesparende Look-ahead-
Checkpoints mit Wiederherstellung bei Fehlern und ein begrenzter nativer Pool für
leere Batch-Staging-Slots. Feste Abnahme: unveränderte deterministische Trajektorien
und Look-ahead-Werte; endliche Retention bei Langläufen; nachgewiesene Allokations-
wiederverwendung, unabhängige Getterwerte und atomare Datenvalidierung bei Fehlern;
sequenzielle CPU-Regressionen. R1/R2 bleiben geschlossen. Live-RT/PHY-Skalierung,
allgemeine CFR-/Protobuf-Allokatorersetzung und GPU-Nachweise gehören nicht dazu.

R4 wurde als eine vollständige Unterphase für den echten lokalen CPU-Server-/
HE-SU-PHY-Pfad umgesetzt. Vorab festgelegter Umfang: getrennte frische Server-/
ns-3-Prozesse, feste Szene `simple_room`, 1/4 Empfänger, 1x1/2x2, 20/40 MHz,
Cache an/aus und Look-ahead-Tiefe 1/4 in sechs repräsentativen Kombinationen;
je drei Prozesspaare bei 10000 RT-Samples, zusätzlich die Cachepaarung des
4-Empfänger-/2x2-/40-MHz-/Tiefe-1-Falls bei 100000 Samples. Vier Epochen mit
je zwei echten HE-SU-PPDUs bei 20 dBm bilden den Arbeitsumfang. Abnahme: produktive
`SionnaEnv.compute_cfr`-Antworten mit geprüfter Identität, Zeit, Dimension und
endlichen Koeffizienten; echte PHY-Empfangsereignisse; numerisch konsistente
statische Cachepaarungen; getrennte Kalt-/Folgelatenzen und Prozess-RSS/HWM;
Cache-/Pool-/Mobilitätsnutzbytes separat; erhaltene Fehlerartefakte und
sequenzielle CPU-Regressionen. Zeit-/RSS-Werte sind deskriptive Beobachtungen
mit festem Samplebudget, keine Leistungsgrenze oder Konvergenzfreigabe.
MU-/MAC-Scheduling bleibt spätere Arbeit; R5 schließt die begrenzte
physikalische CPU-Alterung ab, GPU-Abnahme bleibt R6. Weitere Optimierungen gehören nicht zu diesem R4-Abschluss.

Weitere Profile, Szenen und Optimierungen sind Erweiterungen; sie dürfen
bestehende Abnahmen nicht nachträglich verschärfen oder neue Inkrementketten
begründen. Automatisches Sounding und Synchronisationsfehler bleiben spätere Arbeit.

## 7. Validierung



Die native Suite sionna enthält die schnellen API-, Numerik- und Adapterfälle:

1. API-Defaulttest für den vollständigen legacy-kompatiblen SISO-Vertrag,
   leere EESM-Kalibrierung, fehlendes W[k] und alle vier gemeldeten Betriebsarten.
2. Gültiger 2x2-Vertrag mit dual polarisiertem TX-Element, knotenspezifischer
   Orientierung, explizitem Beta, Identitäts-Precoding, frequenzselektiver
   2x1-Streamauswahl sowie zulässigem 2-TX-/1-RX-/1-Stream-Grenzfall.
3. Zentrale Negativmatrix für nicht endliche, unvollständige,
   widersprüchliche oder nicht unterstützte API-Konfigurationen einschließlich
   Precoding-TX-/NSS-Dimension, unzulässiger Beamforming-/Feedback-/Alterungs-
   Kombinationen, MU-MIMO und fehlendem MCS-Beta.
4. Manuell und über SionnaMimoHelper konfigurierte 1x1-Integration mit
   bytegleicher Array-/Orientierungs-IPC-Nachricht, identischer installierter
   SpectrumWifiPhy-Antennen-/NSS-Konfiguration, gleicher Rauschzahl und
   EESM-Kalibrierung sowie exakt gleichen MMSE-, EESM- und PER-Ergebnissen.
5. Derselbe Integrationsvergleich für eine vollständige offene
   2x2-Konfiguration ohne W[k].
6. Manuell gesetztes und durch SionnaMimoHelper angewendetes
   frequenzselektives komplexes 2x1-W[k] liefern dieselben Koeffizienten,
   installierten NSS, Post-MMSE-SINRs, EESM-SINR und PER.
7. Layouttest eines 2 x 2 x 2-CFR-Tensors mit eindeutig nummerierten
   Koeffizienten.
8. Precoding-Vertragstest für sc/tx/stream-Reihenfolge, explizite
   Frequenzflach-Expansion, Frobenius-Leistung sowie Dimensions-, Endlichkeits-
   und Normierungsfehler.
9. Reversible dB-/Linear-Umrechnung einschließlich 10 dB gleich Faktor zehn.
10. Link-Budget-Test für Sendeleistung, Pfadverlust, \(B\), \(T\) und \(NF\)
    sowie die erwartete Halbierung der SNR bei Verdopplung von \(B\) oder
    \(T\).
11. Flacher orthogonaler 2x2-Kanal: EESM erhält identische Tone-/Stream-SINRs
   unabhängig vom positiven Test-Beta.
12. Frequenzselektiver SISO-Kanal: EESM stimmt mit der analytischen
    Zweitonformel für das konfigurierte Beta überein.
13. SISO-Parität zur direkten ns-3.40-ErrorRateModel-Abfrage für HE MCS
    0, 3, 7 und 11, neun SNR-Punkte von -5 bis 35 dB sowie 32, 400 und
    1458 Byte. Das sind 108 Kombinationen; MCS 11 prüft auch den
    TableBased-Fallback auf Yans.
14. Monotone PER auf einem normierten frequenzselektiven Vier-Ton-Kanal für
    dieselben vier MCS und drei Paketgrößen bei 26 SNR-Punkten von -10 bis
    40 dB. Die 312 geprüften Werte bilden je Konfiguration eine nicht steigende
    Folge mit einem echten PER-Abfall.
15. Exakte Reproduzierbarkeit von Post-MMSE-SINR, EESM-SINR und PER über
    20 Wiederholungen eines komplexen frequenzselektiven 2x2-Kanals.
16. SISO-Test mit \(h=2+j\) und \(\rho=10\); erwartet wird \(\gamma=50\).
17. Orthogonaler 2x2-Kanal \(\mathbf H=\mathbf I\) und \(\rho=20\); jeder
    Stream erhält \(\gamma=10\) und \(\eta=2\log_2(11)\).
18. Zwei diagonale Subcarrier diag(1,2) und diag(2,1) bei \(\rho=8\);
    erwartet werden (4,16), (16,4) und die analytische MI-Kompression.
19. Fester-Precoding-Referenztest für komplexes SISO, Identitätsparität,
    indexgenaues komplexes \(H[k]W[k]\), identische MMSE-Ausgabe zum
    vorberechneten effektiven Kanal und 2x2 mit einem ausgewählten Stream.
20. Ein-Stream-MRT/MRC-Test für frequenzselektives komplexes 2x1-MISO,
    Einheitsleistung von W[k], analytischen Arraygewinn
    \(\rho\Vert h\Vert_2^2\), gemeinsame Phasendrehung, äquivalentes
    1x2-SIMO-MRC, exakte 1x1-Parität sowie die eindeutige Ablehnung von
    Nullkanal und allgemeinem 2x2-MIMO.
21. Deterministischer SVD-/Leistungsallokationstest für diagonale, unitär
    gedrehte, frequenzselektive, rangdefiziente und gleichsinguläre Kanäle.
    Er prüft explizite Stream-/Ranggrenzen, den relativen Rangschwellwert,
    Phasen-/Entartungskonvention, 1x1-Parität und analytische Eigenmode-SINRs.
    Zwei Zweimodenfälle unterhalb und oberhalb der Wasserfüllschwelle prüfen
    aktive Moden, endliche nichtnegative Anteile, exakte Leistungserhaltung,
    Wasserstand, KKT-Bedingungen und mindestens die Gleichleistungsrate.
22. Mindestkanalrang eins beziehungsweise zwei für Rang-1- und orthogonale
    2x2-Kanäle über alle Subcarrier.
23. Spectrumadapter-Test für exaktes Rauschleistungs- und AWGN-Diversity-
    Compensation-Mapping sowie SISO-, Identitäts- und 2x1-Precoding ohne
    doppelte Anwendung von Rauschen, Leistung oder Arraygewinn.
24. Deserialisierung einer alten Nachricht ohne Dimensionsfelder als
    \(N_\mathrm{sc}\times1\times1\).
25. Protocol-Buffer-Rundlauf einer synthetischen 2 x 2 x 2-CFR mit den
    komplexen Werten 1-j bis 8-8j und indexgenauer Prüfung.

26. Helperauswahl für exaktes MRT, quantisierte gleichleistungs-SVD mit
    vollständiger Zustandsidentität und drei Millisekunden CSI-Alter sowie
    räumliche Wasserfüllung. Der Fall vergleicht jedes W[k] mit der bereits
    abgeschlossenen Fabrik, prüft Feedbackbits, Leistungsanteile und
    Gesamtleistung, weist nach, dass Apply exakt dieselben Koeffizienten am
    Adapter installiert, und verwirft die Auswahl nach einer
    Orientierungsänderung.
27. Protocol-Buffer-Rundlauf eines absichtlich umgekehrt eingegebenen
    Zweinutzer-Snapshots. Er prüft die sortierte Nutzerfolge 3, 9, gerichtete
    TX-/RX-Identität, gemeinsamen Zeitstempel und Frequenzraster,
    sc/rx/tx-Indizes sowie heterogene 1x1- und 1x2-RX-Arrays bei gemeinsamem
    Zweiantennensender.
28. Atomare Negativmatrix für doppelte Nutzer, gemischte Zeitstempel und
    Richtungen, abweichende Frequenzraster sowie eine RX-Geometrie, die nicht
    zur CFR-Dimension passt. Jeder Fall wird vor Cacheverwendung als
    `invalid_argument` abgelehnt.
29. Fester-Downlink-MU-Referenzfall mit expliziter Nutzer-/Streamzuordnung,
    exakter Gesamtleistung bei gleichen und ungleichen Spaltengewichten,
    Einzelnutzerparität zu Phase 3 einschließlich 1x1, null Interferenz für
    orthogonale Nutzer und analytischer gewünschter Leistung,
    Inter-User-Interferenz sowie SINR für korrelierte Kanäle.
30. Nutzerspezifischer HE-Vertrag mit zwei MCS, EESM-Beta, Link Budgets und
    Paketgrößen. Beide effektiven SINRs und Paketwahrscheinlichkeiten werden
    gegen direkte Aufrufe des bestehenden EESM- und ErrorRateModel-Vertrags
    geprüft.
31. Atomare Phase-4.2-Negativmatrix für doppelte oder lückenhafte
    Nutzer-/Streamzuordnung, fehlende oder unbekannte Nutzer, Uplinkrichtung,
    abweichendes Frequenzraster, fehlende oder nicht endliche SNR,
    unvollständige HE-Eingaben, NSS-Widerspruch und Paketgröße null. Ein danach
    ausgeführter gültiger Referenzfall weist den unveränderten Vertrag nach.
32. Deterministische ZF-/RZF-Auswahl für orthogonale, korrelierte und
    schlecht konditionierte Kanäle. Der Fall prüft stabile Nutzer-/Spaltenordnung
    unabhängig von der Anforderungsreihenfolge, koeffizientengleiche
    Wiederholung, ZF-Interferenzunterdrückung, endliches explizites RZF,
    Gesamtleistung, Einzelnutzer-MRT-/Phase-4.2-Parität und den 1x1-Grenzfall.
33. Atomare ZF-/RZF-Negativmatrix für mehrere Streams je Nutzer, fehlende
    Nutzer, ungültige Regularisierung oder Rangtoleranz, Überlast, Rangverlust,
    nicht endliche CFR und den noch nicht definierten Mehrantennenempfänger.
    Ein gültiger Aufruf vor und nach allen Ablehnungen liefert identische
    Koeffizienten.


34. Nativer HE-DL-MU-Adapterfall mit umgekehrter Nutzerreihenfolge und von
    Nutzer-IDs verschiedenen STA-IDs. Er prüft zwei MCS, NSS eins und zwei,
    gleiche RU mit analytischer Interferenz und SINR \(5/6\), verschiedene
    RUs mit null Interferenz und SINR 10, nutzerweise PER, Link Budget,
    äquivalente PSD-Leistung sowie den 1x1-Grenzfall.
35. Atomare Adapter-Negativmatrix für unbekannte und nicht adressierte Nutzer,
    falsche Richtung und Präambel, EHT, TX-/RX-/NSS-Dimensionsfehler sowie
    unbekannte Ergebnisnutzer. Ein installierter gültiger MU-Zustand und der
    unveränderte SU-SINR-/PER-Pfad werden vor und nach Ablehnungen verglichen.
36. Echter `HePpdu`-Adapterfall mit AP- und zwei STA-MACs,
    `WIFI_PREAMBLE_HE_MU`, gemeinsamem 2x2-Precoder, unterschiedlichen
    Pfadverlusten und positivem Empfangsgewinn. Die je STA zurückgegebene
    skalare RU-PSD wird mit der zuvor gemeinsam berechneten Matrixreferenz
    verglichen.
37. Korrigierter numerischer RU-Vertrag mit gruppenweiser Precoderleistung,
    ungleichen Spaltennormen und Leistungsbudgets, ausgewählten EESM-Tönen,
    Invarianz außerhalb der Auswahl sowie Ablehnung ungültiger Tonlisten.
38. Unabhängiger Runtime-RU-Fall für 242-, 106- und mittlere 26-Ton-RUs. Er
    prüft Nulltöne, Frequenzzuordnung, fremde RU-Energie mit dem tatsächlichen
    Precoder, das 4:1-Präambelraster und normale Mithörer-/Fremdsenderpfade.
39. Echter Channel-/PHY-Lauf mit zwei adressierten STAs und einem Mithörer.
    Orthogonale Nutzer dekodieren mit analytischer SINR; korrelierte Nutzer
    erreichen die Nutzdatenphase und scheitern. Der Mithörer hält CCA busy,
    erhält aber kein PSDU.

Die eigenständige native Suite `ul-mu-mimo` ergänzt den analytischen
Unterphase-4.7-Fall. Sie prüft den Einzelnutzervergleich mit dem bestehenden
SU-MMSE-/MRC-Kern, orthogonale Nutzer, ZF-Rangverlust, rangdefiniertes MMSE,
den Nah-Fern-Fall mit Referenz-SNRs 100 und 1 sowie getrennte HE-EESM-/PER-
Abbildung für verschiedene MCS und Paketgrößen. ZF liefert im korrelierten
Fall 75 und 0,75; MMSE liefert 87,5 und 0,752475247524752.

Die eigenständige native Suite `he-ul-mu-mimo-phy-adapter` ergänzt zwei
Unterphase-4.8-Fälle mit echten `CtrlTriggerHeader`- und `HePpdu`-Objekten.
Der positive Fall prüft umgekehrte Empfangsreihenfolge, zwei MCS, gemeinsame
242-Ton-RU, analytische orthogonale MMSE-SINRs 4 und 9, PER und äquivalente
Empfangsleistung sowie die orthogonale Trennung zweier 106-Ton-RUs. Der
Teilnahmefall weist nach, dass ein fehlender und ein um eine Nanosekunde
verspäteter Nutzer nicht detektiert und getrennt gemeldet werden. Eine
fremde Trigger-UID wird atomar abgelehnt.

Die eigenständige native Suite `sionna-mimo-csi-feedback` ergänzt zwei Fälle
für Unterphase 3.4. Der Feedbackfall prüft HE und EHT, beide SU-Codebücher,
Bitbreiten und Payloadgrößen, exakt rekonstruierte Grenzindizes, deterministische
Wiederholung, den allgemeinen 3x2-Mehrstromfall, Leistungsrenormierung,
Phasen-/Subraumfehler sowie die Ablehnung nicht semi-unitärer Wasserfüllungs-
Precoder und ungültiger Indizes. Der Alterungsfall prüft Nullalter, getrennte
CSI- und Sende-CFR, Rasterung mit Aktualisierungsintervall und Rückmeldedauer,
statische und orthogonal gedrehte Kanäle, den daraus folgenden SINR-/PER-Abfall,
frische CSI, vollständige Zustandsidentität und den unveränderten 1x1-Fall.

Die sieben reinen Python-Vertragstests prüfen Standard- und explizite
Arraykonfiguration, bytegleiche 1x1-Serialisierung, die sc/rx/tx-Reihenfolge
einer synthetischen 2x2-CFR, die gemeinsame MIMO-Normalisierung sowie die
legacy-kompatible und explizite Knotenorientierung. Zwei Phase-4.1-Fälle
ergänzen denselben Zweinutzer-Rundlauf und die Negativmatrix für Identität,
Richtung, Zeitpunkt, Frequenzraster und heterogene RX-Geometrien. Diese
Tests benötigen weder Raytracing, ZMQ noch eine GPU. Die analytischen
Vergleiche des numerischen Kerns verwenden weiterhin eine absolute Toleranz
von 1e-10; dies gilt auch für Identitäts-Precoding und synthetische
\(H[k]W[k]\)-Referenzen sowie MRT-/MRC- und SVD-Eigenmode-SINRs.
Precoderleistung, Phaseninvarianz, effektiver MRT-Kanal, deterministische
SVD-Basis, Leistungsanteile, Wasserstand, KKT-Gleichheit und die neue
Feedback-Leistungsidentität werden innerhalb 1e-12 geprüft. Die
Link-Budget-/EESM-Vergleiche verwenden ebenfalls 1e-12.
Die Phase-4.2-Parität und Post-MMSE-SINR verwenden ebenfalls $10^{-10}$;
gewünschte Leistung, Inter-User-Interferenz, Precoderleistung, EESM und
ErrorRateModel-Parität werden innerhalb $10^{-12}$ geprüft.
Phase 4.3 prüft ZF-Interferenz und Precoderleistung innerhalb $10^{-12}$ sowie
Einzelnutzer-/1x1-SINR innerhalb $10^{-10}$; deterministische Wiederholungen
werden koeffizientengenau verglichen. Phase 4.7 prüft ZF-/MMSE-SINR und
Einzelnutzerparität innerhalb $10^{-10}$ sowie Interferenz, EESM und PER
innerhalb $10^{-12}$.
Phase 4.4 prüft gleiche-RU-Interferenz, analytische SINR, EESM/PER,
Link Budget und äquivalente Leistung innerhalb $10^{-12}$. Die direkte
HE-MU-PPDU-Integration verwendet relative $10^{-10}$. Der unabhängige
Runtime-RU-Test vergleicht EESM/Spektrum innerhalb $10^{-4}$; diese Grenze
bleibt deutlich unter dem Abstand verschiedener Ton- oder RU-Zuordnungen.
Exakte Invarianz-, Nullenergie-, Adressierungs- und PHY-Ereignisbedingungen
werden separat geprüft.

Die eigenständige native Suite `dl-mu-mimo-runtime` ergänzt zwei schnelle
Fälle für Unterphase 4.5. Der Auswahlfall prüft feste und
korrelationsbasierte Gruppen, stabile Nutzer-/STA-ID-/RU-/NSS-Zuordnung,
lexikographische Gleichstandsauflösung, direkte ZF-/RZF-Parität,
Gesamtleistung, Aktualisierungsraster, Rückmeldedauer, CSI-Alter und die
exakte Installation im Phase-4.4-Adapter. Der Negativfall prüft EHT, Uplink,
falschen AP, fehlende Bindings, unterschiedliche RUs, mehrere Streams,
falsche und zukünftige Zeitpunkte, quantisierte MU-Rückmeldung,
SU-Precoder-Rekonstruktion, Überlast, Rangverlust, Gruppen-/Zeit-Mismatch und
atomare Ablehnung eines älteren Ersatzes.

Der reale Server-Integrationstest konfiguriert 1x2-PlanarArrays an TX und RX,
führt Sionna RT auf der CPU aus und prüft die Form 2 x 2 x 256, 1024 komplexe
Werte und mittlere normierte Leistung eins. Die übrigen sieben Servertests
decken den unveränderten 1x1-Pfad, Mobilität, Kohärenzzeit und Mehrnutzer-
Anfragen ab.

Die ExampleAsTest-Suites enthalten nun zwölf Integrationsprozesse. Die fünf
bestehenden Prozesse führen 1x1, Vollrang-2x2, Rang-1-2x2,
Identitäts-Precoding und 2x1-Streamauswahl über UDP/SpectrumWifiPhy aus und
prüfen widersprüchliches NSS, fehlendes MCS-Beta sowie den
CFR-/PHY-Dimensionsguard. Beamforming ist dabei nicht länger pauschal
reserviert.

Drei neue positive Prozesse führen das Phasenbeispiel mit idealer Auswahl,
grob quantisiertem und drei Millisekunden altem CSI sowie räumlicher
Wasserfüllung vollständig auf der CPU aus. Die Referenzlogs vergleichen alle
maschinenlesbaren Felder. Vier neue negative Prozesse prüfen fehlende
SelectPrecoding-Auswahl, Wasserfüllung mit Quantisierung, MRT mit Alterung und
einen nicht zum Aktualisierungsraster passenden CSI-Zeitstempel. Sie enden
jeweils früh mit Status 2 und einer stabilen configuration_error-Zeile.

### 7.1 Ausgeführte CPU-Validierung

Am 15. August 2026 wurden nach Abschluss der Unterphase 3.5 folgende Prüfungen
auf einem CPU-System erfolgreich ausgeführt:

- gezielter Build von Bibliothek, nativer Testsuite, neuem
  Precoding-Vergleich und bestehendem SU-MIMO-Beispiel unter GCC 13.3
- native ns-3-Suite sionna: 26 von 26 Fällen bestanden. Der neue Helperfall
  vergleicht MRT und SVD einschließlich Feedback, Alterung und Wasserfüllung
  direkt mit den bereits vorhandenen wertbasierten Fabriken, prüft die
  installierten Koeffizienten und Leistungsanteile sowie die Invalidierung
  einer alten Auswahl. Der bestehende SVD-/Leistungsallokationsfall prüft
  zwei frequenzselektive diagonale Moden,
  unitäre Rotation, gleiche Singularwerte, 1x1-Parität, explizite
  Stream-/Rangfehler und nicht endliche Eingaben. Wasserfüllung aktiviert bei
  \(\rho=0{,}5\) nur die starke Mode und bei \(\rho=4\) beide Moden mit den
  analytischen Anteilen 0,59375 und 0,40625; Leistung, Wasserstand,
  KKT-Gleichheit und ideale Rate stimmen mit den Referenzen überein. Die
  bestehenden Phase-1-, Phase-2- und Phase-3.1-/3.2-Fälle bleiben bestanden
- native ns-3-Suite sionna-mimo-csi-feedback: zwei von zwei Fällen bestanden;
  deterministische HE-/EHT-Quantisierung und Rekonstruktion, Leistungs- und
  Fehlerdiagnostik, allgemeines 3x2-SU-Feedback sowie CSI-Alterung mit
  expliziter Zeit- und Zustandsidentität stimmen mit den analytischen
  Referenzen überein. Der Alterungstest weist zusätzlich den erwarteten
  SINR-/PER-Verlust bei orthogonal gedrehtem Sendekanal nach
- SISO-Paritätsmatrix: alle 108 Kombinationen stimmen innerhalb 1e-12 mit der
  direkt aufgerufenen ns-3-Fehlermodellschnittstelle überein
- frequenzselektive Monotonitätsmatrix: alle 312 PER-Werte bestanden
- Reproduzierbarkeit: 20 identische 2x2-Aufrufe mit exakt gleichen Ergebnissen
- ExampleAsTest sionna-example-sumimo-minimal: ein von einem Fall bestanden;
  Vollrang-2x2 erreicht 134,3904 statt 68,1408 Mbit/s bei 1x1, Rang-1-2x2
  erreicht bei PER 1 erwartungsgemäß 0 Mbit/s; Identitäts-Precoding
  reproduziert die analytischen Vollrangwerte und die 2x1-Auswahl erreicht
  23,010300 dB bei voller Gesamtleistung
- ExampleAsTest sionna-example-sumimo-precoding: drei von drei Prozessen
  bestanden; idealer Vergleich, grob quantisiertes und drei Millisekunden
  altes CSI sowie Wasserfüllung liefern die vollständigen stabilen
  Diagnostikzeilen und validation=PASS
- ExampleAsTest sionna-example-sumimo-precoding-negative: vier von vier
  Prozessen bestanden; fehlende Precoder-Auswahl, Wasserfüllung mit
  Quantisierung, MRT mit Alterung und ein off-grid CSI-Zeitstempel liefern
  jeweils die erwartete configuration_error-Zeile
- ExampleAsTest sionna-example-mimo-helper-configuration-negative: drei von
  drei Fällen bestanden; ungültiges NSS, nicht unterstütztes MU-MIMO und
  fehlendes MCS-Beta brechen jeweils früh mit Status 2 und eindeutiger Meldung
  ab
- ExampleAsTest sionna-example-mimo-helper-runtime-negative: ein von einem
  Fall bestanden; eine helperkonfigurierte 2x2-PHY mit 1x1-CFR erreicht den
  erwarteten Dimensionsguard im echten SpectrumWifiPhy-Laufzeitpfad
- reine Python-Vertragssuite: fünf von fünf Fällen in 0,001 s bestanden; der
  separate Legacy-Importlauf bestätigte Sionna 1.2.1, Mitsuba 3.7.1,
  NumPy 1.26.4, TensorFlow im CPU-Modus ohne GPU und ZeroMQ
- gesamte Sionna-CPU-Serversuite: acht von acht Fällen in 153,015 s bestanden;
  der reale 2x2-Fall lief in 1,6164 s, lieferte 2 x 2 x 256 und erfüllte die
  Normalisierung innerhalb 1e-6
- P2P-End-to-End-Test example-sionna-sensing im unveränderten 1x1-Modus:
  drei 1 x 1 x 3072-CFR-Antworten, zwei empfangene UDP-Pakete zu je 1024 Byte
  und Cache-Hit-Rate 0,993056

### 7.2 Migration und Validierung mit Sionna 2.0.1

Am 20. August 2026 wurde die Python-Serverumgebung auf Sionna 2.0.1 und
Sionna RT 2.0.1 aktualisiert. Die reproduzierbare Abhängigkeitsbasis lautet:

- `requirements.txt` fixiert Sionna 2.0.1, Sionna RT 2.0.1,
  Mitsuba 3.8.0, Dr.Jit 1.3.1 und PyTorch 2.9.1; die von Sionna geforderte
  NumPy-Untergrenze ist 2.2.6.
- `requirements_cpuonly.txt` wählt zusätzlich das offizielle CPU-Rad
  PyTorch 2.9.1+cpu.
- TensorFlow wurde aus beiden Requirements und aus dem Server entfernt.
  Der Server erkennt den tatsächlich von Sionna RT gewählten
  Mitsuba-Variantennamen und unterscheidet darüber CUDA- und LLVM-Ausführung.
- Der ns-3-Seed wird bei beiden Raytracing-Pfaden nun mit `seed` explizit
  an `PathSolver` weitergegeben. Damit steuert der Simulationsseed auch die
  stochastische Strahlabtastung; zuvor blieb dort implizit Sionnas
  Standardwert aktiv.
- `Paths.cir()`, `Paths.cfr()`, `PlanarArray` und `PathSolver` behalten
  in Sionna RT 2.0.1 die hier verwendete API. Die CFR-Dimension
  [num_rx, num_rx_ant, num_tx, num_tx_ant, num_time_steps, num_subcarriers]
  und damit der bestehende sc/rx/tx-Datenvertrag bleiben unverändert.

Die aktualisierte CPU-Umgebung bestand folgende Prüfungen:

- strikte Importprüfung für Sionna 2.0.1 und Sionna RT 2.0.1 sowie
  Mitsuba 3.8.0, Dr.Jit 1.3.1, NumPy 2.5.2, PyTorch 2.9.1+cpu und ZeroMQ
- Python-Vertragssuite: fünf von fünf Fällen in 0,003 s bestanden
- gesamte Sionna-CPU-Serversuite: acht von acht Fällen in 155,993 s bestanden;
  der reale MIMO-Fall lieferte auf dem LLVM-Backend erneut eine endliche,
  gemeinsam über alle Antennenpaare normalisierte 2 x 2 x 256-CFR
- native ns-3-Suite `sionna`: 26 von 26 Fällen bestanden
- native ns-3-Suite `sionna-mimo-csi-feedback`: zwei von zwei Fällen bestanden

Damit ist die Sionna-RT-Schnittstelle für 1x1 und 2x2 unter 2.0.1 validiert.
Der Wechsel von TensorFlow zu PyTorch betrifft den vorhandenen RT-Kanalpfad
nicht; TensorFlow ist für ns3sionna nach der Migration keine
Runtimeabhängigkeit mehr.

Der ältere Beispielpfad example-sionna ist in der unveränderten Basis defekt:
Er startet standardmäßig Mode 3 mit Submode 1, berechnet aber keinen
Look-ahead-Zeitpunkt. Dadurch wird kein Receiver angelegt und Sionna meldet
ValueError: Scene has no receivers. Der explizite P2P-Beispielpfad ist davon
nicht betroffen. Eine Korrektur gehört in eine eigene kleine Baseline-Subphase.

### 7.3 Validierung der Unterphase 4.1

Am 20. August 2026 wurden nach der Implementierung von Unterphase 4.1
folgende gezielte Prüfungen erfolgreich ausgeführt:

- Build des Ziels `sionna-test` einschließlich neu erzeugter
  Protocol-Buffer-Bindings
- native ns-3-Suite `sionna` mit allen 28 registrierten Fällen; die zwei neuen
  Fälle decken Rundlauf, Sortierung, Identität, Richtung, heterogene
  RX-Dimensionen und die atomare Negativmatrix ab
- reine Python-Vertragssuite mit sieben von sieben Fällen in 0,004 s
- gesamte Sionna-CPU-Serversuite mit acht von acht Fällen in 171,865 s,
  einschließlich der vorhandenen Mehrnutzer-, 1x1- und 2x2-Pfade
- unveränderte SU-Suites `sionna-mimo-csi-feedback`,
  `sionna-example-sumimo-minimal` und
  `sionna-example-sumimo-precoding`; alle Fälle bestanden
- `sionna-example-mimo-helper-configuration-negative` mit allen drei Fällen;
  insbesondere bleibt der MU-MIMO-Modus des Helpers abgelehnt und nimmt damit
  Unterphase 4.2 nicht vorweg

### 7.4 Validierung der Unterphase 4.2

Am 21. August 2026 wurden nach der Implementierung von Unterphase 4.2
folgende Prüfungen auf der CPU-Referenzplattform erfolgreich ausgeführt:

- gezielter Build des Ziels `sionna-test` mit den vier neuen nativen
  Quelldateien
- native ns-3-Suite `sionna` mit allen 31 registrierten Fällen; die drei
  neuen Fälle decken den festen MU-Precoder, Einzelnutzer- und 1x1-Parität,
  orthogonale und korrelierte Referenzkanäle, Gesamtleistung, nutzerweise
  EESM/PER und die Negativmatrix ab
- reine Python-Vertragssuite mit sieben von sieben Fällen in 0,005 s; damit
  bleiben Serialisierung, Snapshotordnung und heterogene RX-Dimensionen
  unverändert
- unveränderte Suite `sionna-mimo-csi-feedback` erfolgreich
- unveränderte ExampleAsTest-Suites `sionna-example-sumimo-minimal`,
  `sionna-example-sumimo-precoding` mit allen drei positiven Prozessen,
  `sionna-example-sumimo-precoding-negative`,
  `sionna-example-mimo-helper-configuration-negative` und
  `sionna-example-mimo-helper-runtime-negative` erfolgreich
- `git diff --check` ohne Befund

Die Server- und Raytracing-Suites wurden bewusst nicht erneut ausgeführt:
Unterphase 4.2 ändert weder Python noch Protocol Buffers, Serialisierung,
Batching, Cache, ZMQ oder Sionna RT. Die schnelle Python-Vertragssuite und die
nativen Phase-4.1-Fälle prüfen die unveränderten Grenzen direkt.
### 7.5 Validierung der Unterphase 4.3

Am 21. August 2026 wurden nach der Implementierung von Unterphase 4.3
folgende Prüfungen auf der CPU-Referenzplattform erfolgreich ausgeführt:

- gezielter Build des Ziels `sionna-test`; die Änderung bleibt auf die
  bestehenden Phase-4.2-Quell-/Headerdateien und die native Testsuite begrenzt
- native ns-3-Suite `sionna` mit allen 33 registrierten Fällen in 0,024 s;
  die zwei neuen Fälle decken orthogonale, korrelierte, schlecht konditionierte,
  überlastete und rangdefiziente Kanäle, ZF-Unterdrückung, endliches
  deterministisches RZF, Leistung, Ordnung, Regularisierung, Mehrstrom-
  ablehnung sowie Einzelnutzer-/1x1-/Phase-4.2-Parität ab
- reine Python-Vertragssuite mit sieben von sieben Fällen in 0,003 s; damit
  bleiben Serialisierung, Snapshotordnung und heterogene RX-Dimensionen
  unverändert
- unveränderte Suite `sionna-mimo-csi-feedback` erfolgreich
- unveränderte ExampleAsTest-Suites `sionna-example-sumimo-minimal`,
  `sionna-example-sumimo-precoding` mit allen drei positiven Prozessen,
  `sionna-example-sumimo-precoding-negative`,
  `sionna-example-mimo-helper-configuration-negative` und
  `sionna-example-mimo-helper-runtime-negative` erfolgreich
- `git diff --check` ohne Befund

Server- und Raytracing-Suites wurden bewusst nicht erneut ausgeführt:
Unterphase 4.3 ändert weder Python noch Protocol Buffers, Serialisierung,
Batching, Cache, ZMQ, Sionna RT oder einen Serverpfad. Die schnelle
Python-Vertragssuite und die vollständige native Suite prüfen die berührten
und unveränderten Grenzen direkt.

### 7.6 Validierung der Unterphase 4.4

Am 3. September 2026 wurden nach der Implementierung von Unterphase 4.4
folgende Prüfungen auf der CPU-Referenzplattform erfolgreich ausgeführt:

- gezielter Build des Ziels `sionna-test`
- direkte native Suite `sionna` mit allen 36 registrierten Fällen in 0,048 s;
  die drei neuen Fälle decken STA-ID-/Nutzerzuordnung, gleiche und verschiedene
  RUs, MCS/NSS, analytische SINR/PER, Leistung, Dimensions- und
  Adressierungsablehnungen, SU-/1x1-Parität sowie einen echten HE-MU-PPDU ab
- `./test.py -s sionna --verbose` mit einem von einem Suite-Lauf in 3,77 s
- reine Python-Vertragssuite mit sieben von sieben Fällen in 0,005 s; damit
  bleiben Serialisierung, Snapshotordnung und heterogene RX-Dimensionen
  unverändert
- unveränderte Suite `sionna-mimo-csi-feedback` mit einem von einem Lauf in
  3,54 s
- unveränderte ExampleAsTest-Suites `sionna-example-sumimo-minimal` in
  18,69 s, `sionna-example-sumimo-precoding` in 37,52 s,
  `sionna-example-sumimo-precoding-negative` in 4,28 s,
  `sionna-example-mimo-helper-configuration-negative` in 3,82 s und
  `sionna-example-mimo-helper-runtime-negative` in 5,08 s; jeweils ein von
  einem Lauf erfolgreich
- `git diff --check` ohne Befund

Server- und Raytracing-Suites wurden bewusst nicht erneut ausgeführt:
Unterphase 4.4 ändert weder Python, Protocol Buffers, Serialisierung, Batching,
Cache, ZMQ, Sionna RT noch einen Serverpfad. Die schnelle Python-Vertragssuite,
die native Suite und der echte HE-MU-PPDU-Adapterfall prüfen die berührten und
unveränderten Grenzen direkt.

### 7.7 Validierung der Unterphase 4.5

Am 3. September 2026 wurden nach der Implementierung von Unterphase 4.5
folgende Prüfungen auf der CPU-Referenzplattform erfolgreich ausgeführt:

- gezielter Build des Ziels `sionna-test`
- neue native Suite `dl-mu-mimo-runtime` mit beiden schnellen Fällen; feste
  und korrelationsbasierte Auswahl, ZF/RZF, Scheduleridentität,
  Zeitdiagnostik und die vollständige Negativmatrix bestanden
- native Suite `sionna` mit allen 36 bestehenden Fällen erfolgreich
- unveränderte Suite `sionna-mimo-csi-feedback` erfolgreich
- unveränderte ExampleAsTest-Suites `sionna-example-sumimo-minimal`,
  `sionna-example-sumimo-precoding`,
  `sionna-example-sumimo-precoding-negative`,
  `sionna-example-mimo-helper-configuration-negative` und
  `sionna-example-mimo-helper-runtime-negative` jeweils erfolgreich
- reine Python-Vertragssuite mit sieben von sieben Fällen in 0,006 s
- `git diff --check` ohne Befund

Server- und Raytracing-Suites wurden bewusst nicht erneut ausgeführt:
Unterphase 4.5 ändert weder Python, Protocol Buffers, Serialisierung,
Batching, Rohkanalcache, ZMQ, Sionna RT noch einen Serverpfad.

### 7.8 Korrektur der festen Kohärenzzeit

Der Server konvertiert `fixed_coherence_time_ms` einmalig an der
Konfigurationsgrenze in `fixed_coherence_time_ns`:

    T_fixed,ns = T_fixed,ms * 1 000 000

Alle drei festen Zeitpfade verwenden diese Nanosekundendauer. Null aktiviert
weiterhin die dynamische Berechnung. Die neue AST-basierte Vertragssuite prüft
die tatsächliche Konfigurationszuweisung sowie alle drei festen und dynamischen
Zweige ohne Raytracing. Die vollständige Python-/CPU-Serversuite bestand am
11. September mit allen 19 Fällen in 229,102 s. Sie umfasst Datenvertrag,
deterministische Mobilität, feste und dynamische Kohärenzzeit sowie reale
1x1-/2x2-CFRs. Die Serverfixtures verwenden 5 ms statt des früheren Testwerts
100000 ms. Diese Korrektur wurde mit Commit `8c112b6` eingecheckt.

### 7.9 Erneute Validierung der korrigierten Unterphase 4.4

Am 12. September 2026 wurden nach Abschluss der Korrekturen folgende Prüfungen
auf derselben CPU-Referenzplattform erfolgreich ausgeführt:

- Build des Ziels `sionna-test` einschließlich der neuen nativen Testdateien
- `dl-mu-mimo-ru`: Spaltenleistungen 1,5/0,5 bei gleichen und ungleichen
  RU-Budgets, relative Gewichte innerhalb derselben RU, Ablehnung einer Gruppe
  ohne aktive Leistung, der analytische EESM-Gegenfall `[10,0]`, Invarianz
  außerhalb der RU sowie ungültige Tonindizes
- `he-dl-mu-spectrum-ru`: unabhängig festgelegte belegte Tonbereiche für
  Vollband-242-, getrennte 106- und zweigeteilte mittlere 26-Ton-RUs;
  DC-/Null-/Guardausschluss, Frequenzselektivität, Invarianz außerhalb der RU,
  tatsächliche `H W`-Energie einer fremden RU, 312,5-/78,125-kHz-Abbildung der
  gemeinsamen Präambel, atomare Zustandsablehnung sowie physikalische Pfade
  für Mithörer und einen anderen AP
- native Suite `sionna` mit allen 37 Fällen; der neue Fall sendet zwei normale
  HE-DL-MU-PPDUs über `MultiModelSpectrumChannel` an zwei adressierte Stationen
  und einen Mithörer. Beide Stationen dekodieren den orthogonalen Fall mit der
  unabhängig berechneten PHY-SINR, erreichen im korrelierten Fall die
  Nutzdatenphase und melden einen Empfangsfehler. Der Mithörer hält CCA busy,
  dekodiert aber kein PSDU. Gemeinsame Nicht-HE- und HE-Portionen werden damit
  im echten PHY-Ablauf erfasst.
- unveränderte Suite `dl-mu-mimo-runtime`; Phase-4.5-Auswahl, ZF/RZF,
  Scheduleridentität und Negativmatrix bestanden
- unveränderte Suite `sionna-mimo-csi-feedback` erfolgreich
- unveränderte ExampleAsTest-Suites `sionna-example-sumimo-minimal`,
  `sionna-example-sumimo-precoding`,
  `sionna-example-sumimo-precoding-negative`,
  `sionna-example-mimo-helper-configuration-negative` und
  `sionna-example-mimo-helper-runtime-negative` jeweils erfolgreich
- vollständige Python-/CPU-Serversuite mit allen 19 Fällen, einschließlich
  realer 2x2-CFR, erfolgreich
- `git diff --check` ohne Befund

Damit ist das Abnahmekriterium der Unterphase 4.4 nach der Korrektur erfüllt.
Die Gruppenrechnung wird weiterhin einmal je adressiertem Empfänger ausgeführt;
diese bekannte Leistungseinschränkung ändert die funktionale Abnahme nicht.
Uplink und wissenschaftliche EESM-Kalibrierung bleiben spätere Unterphasen;
der Downlink-Helper und Scheduler gehören seit Unterphase 4.6 zum getesteten
CPU-Pfad.

### 7.10 Validierung der Unterphase 4.6

Am 13. September 2026 wurden auf der CPU-Referenzplattform folgende Prüfungen
erfolgreich ausgeführt:

- `./ns3 build sionna-test ns3_wifi_mumimo ns3_wifi_sumimo_minimal
  ns3_wifi_sumimo_precoding`
- die nativen Suites `sionna`, `dl-mu-mimo-runtime`, `dl-mu-mimo-ru`,
  `he-dl-mu-spectrum-ru` und `sionna-mimo-csi-feedback`
- die ExampleAsTest-Suites für SU-Minimal, SU-Precoding, dessen Negativfälle,
  Helper-Konfiguration, Helper-Laufzeit und `sionna-example-mumimo`; der neue
  MU-Vergleich bestand in 206,905 s mit dem stabilen Referenzlog
- `./ns3 run "ns3_wifi_mumimo --eesmBetaLinear=2 --rzfAlpha=0.25 --verify=1"`;
  die Ausgabe endete mit `validation=passed methods=4 channels=2 timings=2`
- `conda run -n sionna-venv python tests/test_imports.py` sowie die Python-
  Vertragstests für Datenvertrag, deterministische Mobilität, Kohärenzzeit und
  Server-Unit-Tests. Die Umgebung meldete Sionna/Sionna RT 2.0.1, Mitsuba 3.8.0
  mit `llvm_ad_mono_polarized`, PyTorch 2.9.1+cpu und keine CUDA-Laufzeit.

Der MU-Pfad verändert weder Python, Protocol Buffers, Cache-Serialisierung noch
den Server. Ein optionaler RTX-3060-Raytracing-Lauf bleibt daher eine Regression
des bestehenden Pfads und keine Voraussetzung für die CPU-Abnahme.

### 7.11 Validierung der Unterphase 4.7

Am 13. September 2026 wurden auf der CPU-Referenzplattform folgende
Prüfungen erfolgreich ausgeführt:

- gezielter Build von `libsionna` und `libsionna-test`; die beiden neuen
  Uplink-Quelldateien und die eigenständige Testsuite wurden übersetzt und
  gelinkt
- `./test.py --no-build -s ul-mu-mimo`: eine von einer Suite bestanden. Der
  analytische Fall prüft beide Detektoren im Einzelnutzergrenzfall,
  orthogonale Nutzer, ZF-Rangverlust, rangdefiniertes MMSE, Nah-Fern-SNRs 100
  und 1 sowie getrennte HE-EESM-/PER-Abbildung
- die Regressionen `sionna`, `dl-mu-mimo-runtime`, `dl-mu-mimo-ru`,
  `he-dl-mu-spectrum-ru` und `sionna-mimo-csi-feedback`: jeweils eine von
  einer Suite bestanden, ohne Fehler, Überspringen oder Absturz
- `git diff --check` ohne Befund

Der neue Kern ändert weder Python, Protocol Buffers, Cache, Server, Scheduler
noch SpectrumWifiPhy. Diese Pfade bleiben für die koordinierte
Uplink-Integration der Unterphase 4.8 unverändert.

### 7.12 Validierung der Unterphase 4.8

Am 14. September 2026 wurden auf der CPU-Referenzplattform folgende
Prüfungen erfolgreich ausgeführt:

- `./ns3 build sionna-test ns3_wifi_mumimo`; Adapter, Tests und erweitertes
  Phasenbeispiel wurden übersetzt und gelinkt
- `he-ul-mu-mimo-phy-adapter`: beide Fälle bestanden. Echte HE-Basic-Trigger-
  und HE-TB-Objekte liefern für eine gemeinsame 242-Ton-RU die analytischen
  MMSE-SINRs 4 und 9; getrennte 106-Ton-RUs bilden zwei Gruppen. Fehlende und
  um eine Nanosekunde verspätete STAs werden getrennt gemeldet, eine fremde
  Trigger-UID wird abgelehnt.
- die nativen Regressionen `sionna`, `ul-mu-mimo`, `dl-mu-mimo-runtime`,
  `dl-mu-mimo-ru`, `he-dl-mu-spectrum-ru` und
  `sionna-mimo-csi-feedback`: jeweils eine Suite bestanden, ohne Fehler,
  Überspringen oder Absturz
- die unveränderten ExampleAsTest-Suites für SU-Minimal, SU-Precoding, dessen
  Negativfälle sowie Helper-Konfiguration und Helper-Laufzeit: jeweils
  erfolgreich
- `sionna-example-mumimo`: der normale Referenzloglauf bestand in 221,483 s.
  Das ideale orthogonale Uplinkbeispiel liefert bei MCS 5 je Nutzer die
  SINR 10000 und PER null. Sequenzielles SU erreicht 50 Mbit/s, gleichzeitiges
  UL-MU 100 Mbit/s und damit exakt den Faktor 2. Der Nah-Fern-Fall liefert
  75 und 0,75; ZF lehnt Rangverlust ab, MMSE bleibt mit SINR 0,5 definiert.
- vollständige Python-/CPU-Serversuite mit allen 19 Fällen in 191,753 s,
  einschließlich Datenvertrag, deterministischer Mobilität, Kohärenzzeit und
  realer 2x2-CFR, erfolgreich
- `git diff --check` ohne Befund

Damit ist das Abnahmekriterium der Unterphase 4.8 erfüllt. Der Adapter bindet
die reale Trigger-/HE-TB-Metadatenebene an den unveränderten Uplinkkern; die
weiterhin idealisierte Synchronisation bleibt in API, Beispielausgabe und
Modellgrenzen ausdrücklich sichtbar.

### 7.13 Phase-5-Ergebnisse und verbleibende Grenzen

Die folgenden Werte stammen aus den dokumentierten CPU-Läufen vom
25. September bis 7. Oktober 2026; historische Messdaten bleiben unverändert.

| Prüfung | Ergebnis | Gültigkeitsgrenze |
| --- | --- | --- |
| 5.1: HE MCS 0, BCC, 32 Byte, 1x1, 20 MHz, 800 ns GI | Beta 1,0383687667; Offset −0,4958921206 dB; AWGN-MAE 0,013024, selektive MAE 0,054886 | erfüllt 0,05/0,10; selektiv verfehlt 0,05; ideales Timing/perfekte RX-CSI, drei Zweitapkanäle |
| R2, 7. Oktober: Pilot im tatsächlichen HE-SU-Empfang | Profil-/Kontext-/Fehlermodelltests, flache und selektive PHY-Rezeption, Chunkaufteilung und Ablauf bestanden | explizite Installation, nicht aggregierte 32-Byte-PSDU; keine neue Link-Level-Kalibrierung |
| 5.2.1: Abstand/Orientierung | zwölf 2x2-Fälle, byteidentische Wiederholungen, Rang zwei an allen Tönen | feste Szene/Geometrien, MMSE-/MI-Diagnostik |
| 5.2.2: Samplekonvergenz | alle zwölf 100000/1000000-Paare bestehen; 10000 Samples scheitern bei Fall 03/Seed 43 | vier Links, drei Seeds; endliche Referenz, keine allgemeine Konvergenzgarantie |
| 5.2.3: Cache/IPC | 64/256/1024 Töne, fünf TX/RX-Formen, 1/16/64 Links; exakte Daten-/RPC-/Payloadprüfungen bestanden | eingefrorene lokale Prozess-IPC, kein Live-RT/PHY-Nachweis |
| 5.2.4/5.2.5: getrennte Abstände/CSI-Alter | 42 bzw. 24 initiale RT-Traces; Wiederholungen, Referenzrechnung und statische Kontrollen bestanden | Rohdaten lokal/unversioniert; analytische Rotation belegt keinen physikalischen Doppler |
| R3: Kopier-/Eigentumsprüfung | großer Matrix-/Loss-Median um 4,81 %/98,87 % verbessert; Matrixziel 20 % verfehlt; kleine Default-Regressionsgrenze 1,10 erfüllt | instrumentierte lokale Baseline, keine universelle Latenzgarantie |
| R3: Zeit-/Link-/Look-ahead-Sweep | 18 Fälle, 54 Prozesspaare, 6912 Epochen, 52200 RPCs; maximale Retention 557056 Byte; ungecacht null | 128 Epochen je Prozess; zwei zusätzliche 1024-Epochen-Läufe bestehen |
| R1, 7. Oktober | sieben frische Seed-Traces, verschobener 20-Dateien-Prüfsatz frisch reproduziert; 129 Studienartefakte verifiziert; strikter Lockcheck | native Conda-CPU-Abnahme, keine Container-/GPU-Freigabe |
| R4, 7. Oktober | 42 frische Prozesspaare, 21 Cachekontrollen, 1890 RPCs und 912 erfolgreiche PHY-Rezeptionen | instrumentiertes lokales LLVM; feste Geometrie und Diagnose-Beta, keine GPU-/PER-Freigabe |
| CPU-Regressionen, 7. Oktober | 57 Sionna- und 35 Wi-Fi-Fälle; 70 Python-Tests bestanden, zwei optionale Exporttests ausgelassen | drei frische RT-Tests separat; hosted CI/CUDA hier nicht ausgeführt |

Die versionierten Referenzen stehen unter
`data/phase5_2_spacing_orientation/`, `data/phase5_2_sample_convergence/`,
`data/phase5_2_cache_ipc/` und in den drei `data/he_mcs0_bcc_32_*`-Dateien.
Sie enthalten Pläne, Konfigurationen, Rohdaten/Hashes und Validierungsurteile.
5.2.4/5.2.5 sind zusätzlich als vollständige lokale Bundles im Artefaktkatalog zugänglich. Die jüngsten Cache-Messungen liegen unter
`/tmp/r3-copy-*`, `/tmp/r3-workload-final` und `/tmp/r3-workload-long`;
temporäre Pfade sind kein portables Reproduktionspaket.

R1, R3, R4 und R5 sind im jeweils festgelegten nativen CPU-Umfang abgeschlossen. Phase 5 insgesamt bleibt
offen: physikalische Alterung und die CPU/GPU-CI-/Backendabnahme. Zusätzliche MCS, Codearten, Paketgrößen,
MIMO-/MU-Profile und physikalischer Doppler besitzen weiterhin keine Freigabe.

Am 7. Oktober 2026 bestanden im bestehenden nativen Conda-CPU-Environment:

- gezielte Neubauten von Tests und beiden betroffenen Benchmarks nach
  Protobuf-/C++-Konfigurationsänderungen;
- strikte Umgebungsprüfung ohne Pinabweichung und tatsächliches
  `llvm_ad_mono_polarized`;
- sieben frische 10000-Sample-Traces: wiederholte Tupel (Run 1 und Run 2)
  liefern byteidentische Kanäle; alternative Runs/Streambereiche leiten andere
  Seeds ab; Run 1/RT-ID 0 erhält 42/43/44;
- verschobener repräsentativer Bundle: 20 Dateien verifiziert, frisches RT
  und eingefrorener Replay mit unabhängiger NumPy-Referenz bestanden; der
  ursprüngliche Szenenpfad war für den RT-Replay nicht verfügbar;
- Bundle der lokalen 5.2.4/5.2.5-Studien: 129 Dateien unverändert verifiziert,
  je ein nativer Replay bestanden; historische Ausführung bleibt unbekannt;
- etablierte CPU-Regressionen sequenziell: sieben native Suites, 58 Fälle;
  98 Python-Tests, davon 96 bestanden und zwei optionale Exporttests ausgelassen.

Die vollständigen lokalen Pakete und unveränderlichen Indexidentitäten stehen
im versionierten Artefaktkatalog. Neue Messdaten bleiben außerhalb von Git;
historische Messhashes, Datensätze und R2 wurden nicht verändert.

### 7.14 R3-Abschluss: begrenzte Mobilitäts- und Pool-Speicherung

Am 7. Oktober 2026 wurde die verbleibende R3-Abnahme als eine Unterphase im
bestehenden nativen Conda-CPU-Environment abgeschlossen:

- 15 vorab festgelegte Fälle: H = 0/1/8/64/1024, WALL/TIME/DISTANCE,
  ns-3 Run 1, Seeds 42/43/44 und explizite Streams 0/1. Alle 300000
  Bewegungsupdates stimmen exakt in Position, Geschwindigkeit, Kontrollzustand
  und lokalem RNG mit einer historienlosen Referenz überein. 1200 Checkpoints
  prüfen Slotidentitäten und Zähler; H = 1024 erreicht 49152 Byte und 1024
  Paarallokationen, danach 18977 Wiederverwendungen. H = 0 bleibt leer.
- 512 ungecachte native RPCs: eine Stagingallokation, 511 Poolhits,
  336 Byte freie Kapazität innerhalb 1048576 Byte; CSI-Belegung bleibt null.
  Wachstum, kleinere Grenzen, Übergrößen, deaktivierter Pool, fehlerhafte
  Batchsuffixe und unabhängige Getterwerte bestehen ebenfalls.
- 16-Epochen-Look-ahead liefert mit H = 0/1/1024 identische Antworten;
  Fehler bei Platzierung/CFR stellen Knotenidentität, Historie und RNG wieder her.
  Sechs zusätzliche echte LLVM-Traces (2x2, 256 Bins, 10000 Samples,
  zwei Epochen bei Anfragezeiten 1/12 ms) stimmen rohbytegenau mit der
  Vor-R3-Implementierung und einer Wiederholung überein.
- beide nativen Benchmarks und Sionna-Tests gezielt neu gebaut; bestehender
  Dependency-Lock und tatsächlicher LLVM-Backendcheck bestanden.
- etablierte CPU-Regressionen sequenziell: sieben native Suites mit 60 Fällen;
  122 Python-Tests, davon 120 bestanden und zwei optionale Exporttests ausgelassen.

Neue Pläne, Rohantworten, CSVs, Logs und Eingangsbytes sind lokal im
[R3-Artefaktkatalog](https://github.com/tkn-tub/ns3sionna/blob/v2.0.0/experiments/r3/catalog.json) mit externem Indexhash
zugänglich. Das verschobene 39-Dateien-Paket verifiziert vollständig; ein neuer nativer
CPU-Lauf reproduziert alle deterministischen Speicher-/Trajektorienfelder exakt. Historische
Messhashes und R1/R2 bleiben unverändert. R3 besitzt keine Live-RT/PHY-Latenz-,
physikalische Doppler-, CFR-/Protobuf-Allokator- oder RSS-Freigabe; R4 ist gemäß Abschnitt 7.15 abgeschlossen, R5 ist im festgelegten CPU-Umfang abgeschlossen; R6 bleibt offen.

### 7.15 R4-Abschluss: Live-CPU-Server-/PHY-Skalierung

Am 7. Oktober 2026 wurde R4 als eine vollständige Unterphase abgeschlossen.
Die feste Abnahme verwendet AMD Ryzen 5 PRO 2500U, Conda/Python 3.12.12,
Sionna/Sionna RT 2.0.1, LLVM und einen Dr.Jit-Thread. Es wurden 14 Einstellungen
mit je drei frischen, sequenziellen Server-/ns-3-Prozesspaaren ausgeführt.

- 42 Prozesspaare und alle 21 Cachepaarungen bestanden; 336 echte HE-SU-PPDUs
  führten zu 912 erfolgreichen vollständigen PHY-Rezeptionen und null Fehlern.
- Alle 1890 echten RPCs und 11556 gelieferten Link-/Zeitsnapshots wurden nach
  Identität, Zeit, Shape, Antennen-/Frequenzgitter, Endlichkeit und Normierung
  geprüft. Native SINR-/PER-/Rangwerte und initiale Rohkanäle der Cachepaare
  erfüllen rtol 1e-4/atol 1e-7. Jedes Antwortartefakt bleibt rohbytegehasht.
- Ungecachte CSI-Belegung, Nutzbytes und Kapazität waren in allen Beobachtungen
  null; größter gecachter Nutzdatenbatch exakt 1671168 Byte. Der getrennte
  strukturelle Stagingpool blieb unter 1 MiB; die Serverhistorien unter acht
  Einträgen pro Knoten, ohne zurückbehaltene Vorhersagezustände.
- Maximales Linux-VmHWM: Server 485756928 Byte (463,25 MiB), nativer Prozess
  35504128 Byte (33,86 MiB). Das sind getrennte Prozessmaxima einschließlich
  Initialisierung/JIT, keine gleichzeitige Summe oder harte Ressourcenfreigabe.
- Alle sieben nativen Suites mit 60 Fällen und die vollständige sequenzielle
  Python-Regression bestanden: 142 Tests, davon 140 bestanden und zwei optionale
  ältere Exporttests ausgelassen. Alle 20 neuen R4-Tests, einschließlich der drei
  Prüfungen des vollständigen Live-Exports, wurden ausgeführt. Die CPU-CI baut
  den neuen nativen Zielnamen; hosted CI/CUDA wurden hier nicht ausgeführt.
- Relative Ausgabe-/Binärpfade werden vor Prozessstart absolut aufgelöst.
  Negative Optionen, fehlerhafte Antwortdaten und echte Prozessfehler testen
  Ausgabeschutz, Fehlerprovenienz, erhaltene Logs und aufgeräumte Peerprozesse.
  Der Regressionrunner setzt außerdem das ns-3-Arbeitsverzeichnis ausdrücklich,
  damit relative Kalibrierfixtures bei Aufruf aus dem Modul gefunden werden.

Die Tabelle aggregiert Folge-Compute-Timer nach Ausschluss der ersten Anfrage
jedes Prozesses; n ist deren Gesamtzahl über drei Prozesse. Median/p95 betreffen
produktive Serverberechnung einschließlich CFR-/Protobufaufbau. T_Run ist der
Median der instrumentierten Simulatorlaufzeit von drei Prozessen. Die übrigen
Stage-/Kalt-/RSS-/Rausch-/PHY-Daten bleiben in den Rohdateien erhalten.

| R/A/MHz/D/Samples | Cache | RPCs gesamt | n Folge | Compute Median/p95 [ms] | T_Run [ms] |
| --- | --- | --- | --- | --- | --- |
| 1/1/20/1/10000 | aus | 96 | 93 | 76.30/86.22 | 2559.73 |
| 1/1/20/1/10000 | an | 12 | 9 | 81.53/93.61 | 375.74 |
| 4/1/20/1/10000 | aus | 384 | 381 | 91.28/104.68 | 12109.87 |
| 4/1/20/1/10000 | an | 12 | 9 | 92.56/96.92 | 434.72 |
| 1/2/40/1/10000 | aus | 96 | 93 | 142.35/149.69 | 4707.52 |
| 1/2/40/1/10000 | an | 12 | 9 | 143.85/149.55 | 631.91 |
| 4/2/40/1/10000 | aus | 384 | 381 | 207.23/229.97 | 27413.48 |
| 4/2/40/1/10000 | an | 12 | 9 | 214.83/308.54 | 1018.10 |
| 1/1/20/4/10000 | aus | 96 | 93 | 90.38/103.13 | 3075.73 |
| 1/1/20/4/10000 | an | 3 | 0 | keine Folgerechnung | 131.37 |
| 4/2/40/4/10000 | aus | 384 | 381 | 421.43/468.02 | 56127.03 |
| 4/2/40/4/10000 | an | 3 | 0 | keine Folgerechnung | 539.58 |
| 4/2/40/1/100000 | aus | 384 | 381 | 1056.19/1165.72 | 136742.54 |
| 4/2/40/1/100000 | an | 12 | 9 | 1067.37/1156.90 | 4474.43 |

Cache reduziert tatsächliche Requests je Prozess von 32 auf 4 beim Einempfänger-
Tiefe-1-Fall und von 128 auf 4 beim Vierempfängerfall; Tiefe 4 reduziert sie
jeweils auf 1. Aus den gemessenen Medianen folgt zum Beispiel 56,13 s gegenüber
0,54 s für den Vierempfänger-/2x2-/40-MHz-/Tiefe-4-Fall. Das ist eine beobachtete
Wirkung des bestehenden Caches auf diesem Host, kein universelles Latenzziel.
100000 statt 10000 Samples erhöht die Folge-Compute-Mediane im
Vierempfänger-/2x2-/40-MHz-/Tiefe-1-Fall von ungefähr 207 auf 1056 ms ungecacht.
Dies ist ein Kostenvergleich und keine zusätzliche Samplekonvergenzfreigabe.

Der [R4-Artefaktkatalog](https://github.com/tkn-tub/ns3sionna/blob/v2.0.0/experiments/r4/catalog.json) hält das vollständige
lokale Bundle, dessen externen Indexhash, Plan, Rohdaten, Laufstatus,
Nachprüfungen und die Auswertungs-/Regressionslogs fest. Das Bundle wurde nach
Verschiebung mit seinem externen Hash geprüft; Messzeitpunkt-Quellidentitäten
und die historischen R1/R2/R3-Artefakte wurden nicht ersetzt. Die vorherigen
Pfad-/ACK-Diagnosen und der unvollständige 0-dBm-Lauf bleiben als lokale
Fehler-/Kontrolldaten erhalten und werden nicht als bestandene Abnahme gezählt.

R4 ist im festgelegten instrumentierten CPU-Messumfang abgeschlossen.
Weitere Szenen, PHY-/MU-/MAC-Lasten, Pools, universelle RSS-/Leistungsgrenzen,
R5 schließt die begrenzte physikalische CPU-Alterung ab; GPU-Abnahme bleibt R6.

### 7.16 R5-Abschluss: physikalische CSI-Alterung

Am 8. Oktober 2026 wurde R5 als **eine vollständige Unterphase** im vorab
festgelegten CPU-Umfang abgeschlossen. Der [R5-Vertrag](r5-physical-aging.md)
definiert den begrenzten Umfang; `tools/benchmark_physical_aging.py` führt ihn
mit dem bestehenden nativen Beispiel `ns3_wifi_sumimo_benchmark.cc` aus.

**Bewegungs-/Dopplervertrag.** `simple_room`, 5180 MHz, 20 MHz mit 256 FFT-Bins,
2x2-Arrays mit 0,5 Lambda, TX/RX bei (3,2,2)/(4,3,1) m und Azimute 90/90 oder
90/0 Grad bleiben fest. RX bewegt sich mit v=(1,0,0) m/s beziehungsweise
v=0 als Kontrolle; TX und Szeneobjekte sind stationär. Run 1/Streams 0–1,
Seeds 42/43/44, 100000 Samples, Tiefe 3 und ein LLVM-Thread bilden die feste
Abnahme. Zwei frische Wiederholungen je Einstellung prüfen Determinismus.
Senden erfolgt bei 50 ms; Sounding liegt 0/1/5/20/50 ms davor.

`position` verwendet die produktive `SionnaEnv.compute_cfr`-Berechnung mit
konstanter Geschwindigkeit/Richtung und tatsächlicher Position
\(p_{rx}(t)=p_{rx}(0)+vt\) an jedem Anfragezeitpunkt, ohne Wandkontakt.
`doppler` berechnet echte Sionna-RT-Pfade an der Ausgangsgeometrie und ruft
`Paths.cfr` mit RX-Geschwindigkeit, 1 kHz und 51 Zeitpunkten auf. Für jeden
Antennenpfad gilt lokal

\[
 \widetilde H[k,t]=\sum_p a_p(0)
   e^{j2\pi\nu_p t}e^{-j2\pi f_k\tau'_p}.
\]

\(\nu_p\) stammt aus der physikalischen Geschwindigkeitsprojektion der
Sionna-Pfade; \(\tau'_p\) verwendet dieselbe Delay-Normierung wie der Server.
Bei stationären Streuern/TX gilt \(|\nu_p|\leq |v|f_c/c\), hier etwa 17,28 Hz.
Doppler hält Pfadtopologie, Amplituden, Richtungen und Delays an der
Ausgangsgeometrie fest. Seine exportierten Positionen beschreiben die
korrespondierende lineare Trajektorie; `configuration.pb` und `paths.npz`
halten den tatsächlichen Zeit-null-Anker. Das ist eine lokale physikalische
Näherung und wird getrennt von der geometrisch nachgeführten Berechnung
berichtet. Beide Modelle werden nur am Zeit-null-Anker auf Gleichheit geprüft.

Jeder Zeit-Snapshot erhält seine eigene Leistungsnormierung und seinen
Wideband-Verlust, ohne künstliche Energie-/Singularwertinvarianz:

\[
 q(t)=\frac{1}{4N_{sc}}\sum_{k,r,x}|\widetilde H_{rx}[k,t]|^2,\qquad
 H[k,t]=\widetilde H[k,t]/\sqrt{q(t)},\quad L_{wb}(t)=-10\log_{10}q(t).
\]

**Getrennte CSI und native Abstraktion.** Die neue native Aktion
`physical-aging --input=<Sendesnapshot> --csiInput=<Soundingsnapshot>` prüft
gerichtete IDs 0->1, explizite 2x2-Dimensionen, passende streng aufsteigende
256-Ton-Gitter, endliche Positionen/Koeffizienten/Verluste, Normierung und
Nanosekundenintervalle, bevor sie eine Ausgabe anlegt. Der Runner prüft
zusätzlich das feste Gitter (-128..127)*78125 Hz und tatsächliche Geometrie.
Aus \(\hat H[k,t_{csi}]\) erzeugt `MimoCsiAgingModel::Select` gleichleistungs-
SVD \(W[k]=V_{csi}[k]\), \(\|W[k]\|_F^2=2\). MMSE verwendet ausschließlich
\(H[k,t_{tx}]W[k]\) und den Sendekanalverlust \(L_{wb}(t_{tx})\):

\[
 E[k]=\left(I+\frac{\rho(t_{tx})}{2}
 W^H[k]H^H[k,t_{tx}]H[k,t_{tx}]W[k]\right)^{-1},\qquad
 \gamma_s[k]=1/E_{ss}[k]-1.
\]

Gesamtleistung 20 dBm, 290 K und 7 dB Rauschzahl bleiben unverändert.
Alle Alter verwenden denselben unveränderten Sendesnapshot. Perfekte RX-CSI
bleibt erhalten. `csi_time_ns`, `transmission_time_ns` und `csi_age_ns` stammen
aus den zwei Rohantworten; `initial_time_ns` bezeichnet in dieser Aktion den
Soundingsnapshot, nicht den Doppleranker. Updateintervall ist explizit null,
Feedbackdauer entspricht dem Alter. Die 5-ms-Cachegültigkeit ist weder
CSI-Alter noch Feedbackdauer und wird hier nicht als Precoder-Ablauf benutzt.
Die bestehende analytische Rotation bleibt als separate Numerikkontrolle erhalten.

Die phaseninvariante Tonkorrelation lautet
\(C_k=|\langle\hat H_k,H_k\rangle|/(\|\hat H_k\|_F\|H_k\|_F)\).
Der relative Koeffizientenunterschied verwendet \(\|H_k-\hat H_k\|_F/\|H_k\|_F\).
Exportiert werden beide Verluste, Delays, Zeitstempel, Ton-SINRs, Rang,
Singularwerte, MI-SINRs, MI-Effizienz und deskriptive Laufzeiten.

**Abnahme.** 48 frische Trajektorien ergeben 240 gespeicherte Zeit-Snapshots,
24 vollständige Doppler-Pfadsätze und 240 native Sounding-/Sendeauswertungen.
Alle bestehen: unabhängige NumPy-SVD/MMSE/MI und Sendebudget mit rtol/atol
1e-8, Singularwerte 1e-10; unabhängige Doppler-Pfadsumme mit rtol 2e-4/atol
2e-9; stationäre/Nullalter-Kontrollen, physikalische Geschwindigkeitsgrenze,
Delay-/Geometrie-/Gitterprüfungen, identische rohe Wiederholungskanäle und
deterministische native Metriken. Frische Vollstream-SVD erreicht den separat
geprüften gleichen-Leistungs-Logdetwert; verzögerte MMSE-MI überschreitet ihn
nicht. Positive Bewegungsalter verändern den Kanal nachweislich. Eine monotone
Per-Stream-SINR- oder MI-Abnahme wird weder vorausgesetzt noch behauptet.

Bei 1 m/s und 50 ms Alter ergeben sich folgende Werte. Die Korrelation ist der
Median über 256 Töne. Bereiche betreffen genau drei numerisch gepaarte Seeds,
nur Wiederholung 0; Wiederholung 1 liefert dieselben Werte.

| TX/RX-Azimut | Modell | Tonkorrelation Median [Seedbereich] | MI-Verlust Median [Seedbereich], bit/s/Hz |
| --- | --- | --- | --- |
| 90/90 Grad | position | 0.966705 [0.966705, 0.966744] | 1.551614 [1.551614, 1.553167] |
| 90/90 Grad | doppler | 0.968684 [0.968684, 0.968718] | 1.556055 [1.556051, 1.557541] |
| 90/0 Grad | position | 0.744658 [0.744544, 0.744658] | 0.795591 [0.795219, 0.795592] |
| 90/0 Grad | doppler | 0.752550 [0.752435, 0.752550] | 0.733664 [0.733184, 0.733665] |

Die engen Seedbereiche sind Sample-/Solver-Sensitivität bei derselben Geometrie,
keine unabhängigen Szenenrealisationen oder statistischen Konfidenzintervalle.
Der Verlust kann mit dem Alter nichtmonoton verlaufen; die Rohreihen bei
0/1/5/20/50 ms und der Plot erhalten diese Information. 100000 Samples sind
hier ein festes Budget und kein neuer Konvergenznachweis.

Sequenzielle CPU-Regressionen: sieben native Suites mit 60 Fällen sowie
153 Python-Tests, davon 148 bestanden und fünf optionale ältere Exportprüfungen
übersprungen. Alle elf R5-Tests wurden ausgeführt, einschließlich kompletter
Exportabnahme und absichtlich fehlender Pfade, geänderter Konfiguration/Policy
und veränderter/regehashter nativer SINR-Daten. Alte SU-/analytische Alterungs-
und MU-Verträge bleiben durch ihre bestehenden Tests abgedeckt.

Der [R5-Artefaktkatalog](https://github.com/tkn-tub/ns3sionna/blob/v2.0.0/experiments/r5/catalog.json) enthält das lokale
vollständige 574-Dateien-Bundle, seinen externen Indexhash, Rohdaten, Plan,
Quell-/Laufidentitäten und Prüfprotokolle. Die verschobene Kopie verifiziert
vollständig. Das ist Integritätsprüfung, kein neuer portabler Live-RT-Replay.
Der frühe 10000-Sample-Smoke und der wegen ungenauer geerbter Seed-/Zeit-
Metadaten gestoppte erste 100000-Sample-Lauf bleiben separate Kontrolldaten.
Nur `acceptance-final` zählt zur Abnahme; historische R1–R4-Messhashes bleiben
unverändert. Die PDF wird nach der finalen Dokumentationsänderung genau einmal
im vorhandenen CPU-Environment erzeugt und separat validiert.

R5 ist damit im festgelegten physikalischen CPU-Alterungsumfang abgeschlossen.
Automatisches Sounding, MAC-Feedback, produktiver Server-Dopplerdispatch,
bewegte Streuer, neue Abstand-/Elevations-/Roll-/NLOS-Szenen, größere statistische
Studien, PER-/Goodput-Kalibrierung und GPU-Nachweise bleiben spätere Arbeit.
Phase 5 insgesamt bleibt wegen R6 und der dokumentierten Profil-/Szenengrenzen offen.

### 7.17 R6: Backendvergleich und vollständiges Reproduktionspaket

R6 ist seit dem 20. Oktober 2026 auf Anwenderentscheid **abgeschlossen**.
Die CPU-Regressionen und alle zwölf CPU-/CUDA-Vergleiche auf der RTX 3060
bestanden. Der verbleibende JSON-Parser-Test wird auf Anwenderwunsch erlassen.
Damit sind Phase 5 und die ns3sionna-MU-MIMO-Implementierung im vereinbarten
Umfang abgeschlossen. Eine separate CUDA-CI-Ausführung und abschließende
Bundleprüfung werden nicht als durchgeführt ausgewiesen.
Die folgenden Prüfberichte beschreiben frühere Zwischenstände.

`benchmark_backends.py` startet getrennte frische CPU-/CUDA-Prozesse und setzt
vor dem Import der variantenspezifischen Sionna-Klassen exakt
`llvm_ad_mono_polarized` beziehungsweise `cuda_ad_mono_polarized`.
Eine tatsächliche Dr.Jit-Auswertung muss [2,3] ergeben; ein LLVM-Fallback
erfüllt die CUDA-Abnahme nicht. Beide Seiten verwenden denselben vollständigen
Python-Lock einschließlich CPU-PyTorch: Der CUDA-Raytracer wird durch
Mitsuba/Dr.Jit ausgeführt, die MIMO-Abstraktion weiterhin ausschließlich durch
den nativen ns-3-Kern. Variant, Paketversionen, Lockhash, Treiber-/GPU-Ausgabe,
Konfiguration, Roh-CFR, native Kommandos, Messzeiten und Dateihashes werden
gespeichert. Fehler und Zeitüberschreitungen behalten Logs und einen getrennten
fehlgeschlagenen beziehungsweise unvollständigen Ausführungsstatus.

Die feste Matrix verwendet `simple_room`, 5180 MHz, 20 MHz/256 FFT-Bins,
explizite 2x2-Arrays mit Abstand 0,5 lambda, Positionen (3,2,2)/(4,3,1) m,
TX-/RX-Azimute 90/90 und 90/0 Grad, Seeds 42/43/44, Run 1, Streams 0/1,
100000 Samples, Tiefe 3, einen LLVM-Thread und zwei frische Wiederholungen.
Das sind zwölf Traces pro Backend; andere Budgets bleiben Diagnostik.
Die produktive CFR-Normalisierung erfüllt

\[
  \frac{1}{N_\mathrm{sc}N_\mathrm{rx}N_\mathrm{tx}}
  \sum_k\Vert H_b[k]\Vert_F^2=1,
  \qquad b\in\{\mathrm{CPU},\mathrm{CUDA}\}.
\]

Der gleiche native Open-Loop-Kern berechnet pro Backend bei gleicher
Gesamtsendeleistung und perfekter RX-CSI

\[
 E_b[k]=\left(I+\frac{\rho_b}{2}H_b^H[k]H_b[k]\right)^{-1},
 \quad\gamma_{b,s}[k]=\frac{1}{[E_b[k]]_{ss}}-1,
 \quad\rho_b=\frac{P_\mathrm{tx}10^{-L_b/10}}
 {k_\mathrm{B}TB10^{F/10}}.
\]

\[
 \gamma_{b,s}^{\mathrm{eff}}
 =\exp\!\left(\frac{1}{N_\mathrm{sc}}
   \sum_k\ln(1+\gamma_{b,s}[k])\right)-1,
 \qquad
 \eta_b=\frac{1}{N_\mathrm{sc}}
   \sum_{k,s}\log_2(1+\gamma_{b,s}[k]).
\]

Alle gespeicherten Ergebnisse werden gegen unabhängige NumPy-SVD-/MMSE-/MI-
Referenzen und optional durch erneutes natives Replay geprüft. Gepaarte
CPU-/CUDA-Vergleiche und backendinterne Wiederholungen übernehmen die bestehende
Konvergenzpolicy: Pfadverlustabweichung höchstens 0,5 dB, kein geänderter
Tonrang, Singularwerte mit rtol 0,05/atol 1e-7, Ton-SINR höchstens 1 dB,
effektive SINR höchstens 0,5 dB und MI höchstens 0,2 bit/s/Hz. Vor dem
Logarithmus gilt die SINR-Untergrenze 1e-12. Jeder Ton, Seed und jede
Wiederholung muss bestehen; die Toleranzen werden nach GPU-Messungen nicht
nachträglich verändert. Komplexe CFR-Abweichungen

\[
 \epsilon_H=\frac{\Vert H_\mathrm{CUDA}-H_\mathrm{CPU}\Vert_F}
                   {\Vert H_\mathrm{CPU}\Vert_F}
\]

und Bytegleichheit bleiben separate Diagnostik, weil backendabhängige
Pfadentdeckung und Reihenfolge verschieden sein können. Es wird weder eine
allgemeine Samplekonvergenz noch ein Geschwindigkeitsgewinn oder ein neues
PER-/Durchsatzprofil behauptet.

`run_r6_gpu.sh` führt den gesamten Ablauf auf einem Linux-Rechner mit RTX 3060
aus: externe Bundlehashprüfung, sichere Quellenextraktion, isolierte Python-
Umgebung, frische Protobuf-Bindings, nativer Build, sequenzielle CPU-Regression,
echter CUDA-Probe, beide Messungen, unabhängiges und natives Audit, R6-Tests,
Bundleexport, Verschieben und erneutes Replay. Die notwendige einmalige
Installation nativer Systembibliotheken und die konkreten Transferbefehle
stehen im Backendvertrag. Automatische Systemänderungen erfolgen nicht.
Die neue `.github/workflows/cuda.yml` nutzt denselben Ablauf auf einem
Self-Hosted-Runner mit Labels `self-hosted,linux,x64,gpu`. Sie ist ausschließlich
manuell auslösbar; CUDA-Ausfälle werden nicht als erfolgreiche Skips behandelt.
Die vorhandene CPU-CI bleibt bestehen und übernimmt die neuen R6-Tests.

Das vollständige lokale Reproduktionspaket enthält rohe Backendstudien,
Konfigurationen, Szene, Ergebnisse, den vollständigen relevanten lokalen
ns-3-Quellbaum einschließlich PHY-Anpassungen und Modul, Lock, Tests,
Quellinventar/-hashes und Wiederaufbaubefehle. Buildausgaben, Git-Metadaten,
Caches, Plots, PDFs und lokale Experimentverzeichnisse werden ausgeschlossen.
Die Quellen sind ein identifizierter Working-Tree-Snapshot, kein vorgetäuschter
sauberer Upstream-Checkout. Historische Studien können zusätzlich unverändert
exportiert werden. Bibliotheken und Python-Wheels bleiben externe
Installationsvoraussetzungen. Ein außerhalb des Bundles aufbewahrter Indexhash
authentifiziert die vollständigen Payloads; `gpu_pending` wird beim Verpacken
nicht in eine GPU-Abnahme umgedeutet.

Lokal liefen zwölf echte CPU-Traces mit 3072 Tonauswertungen erfolgreich.
Der strikte CPU-Lock-/Systemcheck und sieben native Testsuiten bestanden.
Die sequenzielle Python-Regression führte 165 Tests aus: 160 bestanden,
fünf optionale ältere Exporte waren nicht ausgewählt. Die abschließende
R6-Suite bestand separat alle 13 Tests, einschließlich aller zwölf nativen
CPU-Replays, wissenschaftlicher Negativfälle, manipulierten Exporte,
Timeout-/Fehlerartefakte und sicherer Remote-Bundleextraktion. Gemessene
Initialisierung 2,43–7,51 ms, CFR 658,62–767,89 ms und nativer Subprozess
31,25–36,55 ms sind rein deskriptiv. Die lokale CUDA-Probe schlug auf dem
CPU-Rechner explizit fehl. Der [R6-Katalog](https://github.com/tkn-tub/ns3sionna/blob/v2.0.0/experiments/r6/catalog.json)
identifiziert Messungen, verschobenes Bundle, Transferarchiv, Audits und die
genau einmal nach dieser finalen Dokumentationsänderung erzeugte PDF.

Der Anwender führt das Transferpaket auf der RTX 3060 aus und liefert
`r6-results.tar.gz` zurück. Erst nach unabhängiger Prüfung dieser tatsächlichen
GPU-Ergebnisse und gesondertem CI-Nachweis kann R6 als hardwarevalidiert
abgeschlossen werden. Bis dahin bleibt Phase 5 in diesem Punkt offen.


Die Korrektur vom 12. Oktober 2026 unterstützt nun ausdrücklich bereits
installierte Conda-Umgebungen durch `--use-existing-environment`. Dieser Modus
verwendet den aktiven Interpreter mit Python >=3.11, erzeugt keine neue venv
und installiert keine Pakete. Das ursprüngliche pauschale Python-3.12-Gate und
der NumPy-2.5.2-Lock passten nicht zur vorhandenen Python-3.11-/NumPy-2.4.4-
Umgebung. Die Korrektur bewahrt die wissenschaftlichen Mess- und Backendkriterien:
Sionna/Sionna RT 2.0.1, Mitsuba 3.8.0 und Dr.Jit 1.3.1 bleiben erforderlich;
alle aufgelösten Paketversionen, die tatsächliche Python-Version sowie
Abweichungen vom ursprünglichen Lock werden dokumentiert. CPU und CUDA müssen
dieselben aufgezeichneten Python-/Paketversionen verwenden. CUDA-PyTorch
2.9.1+cu128 ist dadurch zulässig; die Link-Abstraktion bleibt in ns-3.
Vendored Distribution-Metadaten werden über dieselbe Versionsauflösung wie
beim bisherigen Lockcheck behandelt. Ein bestehendes Environment wird nicht
nachträglich als exakte Reproduktion des CPU-Locks bezeichnet.

Das kleine lokale Updatearchiv
`experiments/r6/r6-existing-environment-update.tar.gz` enthält drei zusammen
zu übertragende Dateien. Nach Prüfung des unveränderten ursprünglichen Bundles
kopiert der aktualisierte Launcher Runner und Tests in den extrahierten
Quellbaum. `logs/runner-overlay.json` hält Original-/Updatehashes und den
verwendeten Interpreter fest. Der Anwender aktiviert auf `hpc3` seine bestehende
`sionna2`-Umgebung, entpackt das Update neben `bundle/` und startet
`r6-env-update/run_r6_gpu.sh --use-existing-environment` mit einem neuen
Ausgabeverzeichnis. Das Originalbundle und dessen externer Indexhash bleiben
unverändert. Die Remote-Ausführung übernimmt der Anwender.

Lokal bestanden alle 18 R6-Tests, einschließlich des tatsächlich ausgeführten
Shellpfads ohne venv-/Paketinstallation, Python-3.11-/CUDA-PyTorch-Provenienz,
Ablehnung verschiedener CPU-/CUDA-Umgebungen, unabhängiger Auswertung vorhandener
Exporte und sicherer Bundleextraktion. Zwölf frische CPU-Traces unter dem neuen
Modus bestanden erneut native MMSE-/MI- und NumPy-Prüfungen. Der aufgezeichnete
Environmentmodus und die Abweichungen bleiben auch beim verlagerten Audit
sichtbar. Die vollständigen CPU-Regressionen, das lokale Updatearchiv und die
nach dieser abschließenden Dokumentationsänderung einmal erzeugte PDF werden
im R6-Katalog mit getrennten Prüfnachweisen festgehalten. Die eigentliche
RTX-3060-Messung und CUDA-CI-Abnahme bleiben ausstehend.

Der erste Remote-Regressionslauf im bestehenden Environment zeigte einen
unvollständigen Overlay: Die Python-Dateien waren aktualisiert, der im Bundle
enthaltene Shell-Launcher jedoch noch unverändert. Dessen erneuter Aufruf im
Shellpfad-Test wies `--use-existing-environment` zurück, bevor eine frische
CPU-/CUDA-Messung begann. Die Korrektur kopiert alle drei Begleitdateien,
einschließlich `run_r6_gpu.sh`, und protokolliert ihre Original-/Updatehashes.
Der Regressionstest beginnt mit drei veralteten Dateien und prüft deren
vollständige Ersetzung sowie die Hashnachweise. Das lokale Folgearchiv heißt
`experiments/r6/r6-runner-overlay-update.tar.gz`. Mit `--source` kann der Anwender
den bereits kompilierten, zuvor bundleverifizierten Quellbaum wiederverwenden;
ein neues Ausgabeverzeichnis bewahrt die ursprünglichen Fehlerlogs. Die
wissenschaftlichen Kriterien und der ursprüngliche Bundleindex bleiben gleich.

Auf Wunsch des Anwenders verwendet `--use-existing-build --source=<ns3-Pfad>`
den ursprünglichen vorhandenen ns-3-Quellbaum und dessen kompilierte Programme
sowie das aktive Conda-Environment. Dieser Modus extrahiert keine neue Kopie,
konfiguriert und kompiliert nicht, regeneriert keine Bindings und installiert
keine Pakete. Lediglich die drei Begleitdateien des R6-Launchers werden im
gewählten Quellbaum aktualisiert. `logs/build-reuse.json` dokumentiert Pfade
und Hashes des vorhandenen Testrunners, der Sionna-Testbibliothek, der drei
Benchmarkprogramme und der drei Bindings. Fehlende oder mehrdeutige Artefakte
werden ohne automatischen Build abgewiesen. Regressionen, CUDA-Probe,
gepaarte Messungen, unabhängige und native Prüfung sowie Paketierung bleiben
erforderlich. Die Tests prüfen vorhandene und fehlende Buildartefakte,
unveränderte Bindings und das Ausbleiben jeglichen ns-3-Aufrufs. Quell- und
Binäridentitäten werden getrennt aufgezeichnet; ein frischer Buildnachweis wird
bei Wiederverwendung nicht behauptet. Das lokale Übertragungsarchiv heißt
`experiments/r6/r6-existing-ns3-update.tar.gz`.

### 7.18 Validierung des reziproken HE-Rückkanals

Auf ai1 im vorhandenen `sionna-venv` wurden Modell, Tests und MU-Beispiele neu
gebaut. Alle sieben Suiten `sionna`, `dl-mu-mimo-runtime`,
`he-effective-sinr-mapping`, `he-dl-mu-spectrum-ru`, `wifi-block-ack`,
`wifi-mac-ofdma` und `wifi-txop` bestanden. Neue Tests prüfen komplexe
Transposition ohne Konjugation, die erste Uplinkanfrage, umgekehrte P2MP-
Nebeneinträge, Ablauf und deaktiviertes Caching sowie analytischen 1×8-
Kombinationsgewinn ohne doppelten AWGN-Gewinn und unverändertes Downlink-W.
Das native MU-Referenzbeispiel bestand zusätzlich vier DL-Verfahren, zwei
Kanäle, zwei CSI-Zeitfälle und drei UL-Verfahren. Seine expliziten EESM-/RZF-
Referenzparameter wurden nicht für die TCP-Experimente verwendet.

Vier serielle TCP-Läufe verwendeten identische aktuelle Quellen, Seed/Run 1,
statische Apartmentpositionen, 2×4 AP-Ports, eine Antenne/NSS je STA, 20 MHz,
20 dBm Gesamtleistung, NF 7 dB, ZF/adaptive/ideal-CSI im Downlink und jeweils
einen frischen eigenen Server mit `RT_FAST=false`. Das Messfenster war 1–10 s.
Innerhalb jedes Paares unterscheiden sich nur der Rückkanalmodus und dessen
zwei beschreibende Konfigurationsfelder.

| STAs | legacy24 Mbit/s | reciprocal-he Mbit/s | Änderung |
|---|---:|---:|---:|
| 1 | 41,0381 | 82,3221 | +100,60 Prozent |
| 8 | 72,3962 | 202,7500 | +180,06 Prozent |

Der Acht-STA-Legacylauf reproduziert Durchsatzintervalle, STA-Summary,
MU-Summary und Gruppengrößen der verbesserten November-8-Referenz bytegenau.
Im HE-Modus sinken die Acht-STA-Uplink-Daten-PPDUs von 39.191 auf 4.100;
4.050 sind aggregiert, maximal 45 MPDUs je PPDU. Alle TCP-Uplinks verwenden
HE, NSS 1 und MCS 0–9. Rückkanal-Sendezeit je zugestelltem TCP-Gbit sinkt um
52,81 Prozent, bei einem STA um 76,94 Prozent. Alle STAs erhalten mehr Daten;
die neuen Acht-STA-Einzelraten liegen zwischen 16,81 und 31,58 Mbit/s.
Die Offlineprüfung bestätigt PHY-Dauer und Gesamtleistung für 174.385
PPDUs im Messfenster. Tatsächliche MU-Gruppengrößen werden weiter ausgewiesen.

Dies sind gezielte Einzel-Seed-Integrationsmessungen. Reziprozität, HE-Raten,
Aggregation und RX-Kombination werden gemeinsam verglichen, nicht einzeln
abgetragen. Absolute Acht-STA-Rückkanal-Sendezeit und Retry-Markierungsanteil
steigen mit dem höheren Verkehr; der belegte Effizienzgewinn betrifft Zeit
je zugestelltem Bit und weniger konkurrierende PPDUs. Weitere MAC-/TCP-
Optimierung und das getrennte BAR-Zeitbudgetproblem bleiben offen.

Rohdaten, Build-/Testlogs, Kommandoablauf und reproduzierbare Offlineprüfung
liegen unter `analysis/reverse-path-20261109` im Workspace. Die Modell-PDF
wird nach dieser abschließenden Dokumentationsänderung genau einmal erzeugt.

### 7.19 Gesättigte UDP-Kontrollen und SU-Antennenskalierung

Beide Performance-Monolithen unterstützen nun `--transport=tcp|udp`, ihre
Shellrunner und beide Sweeps `TRANSPORT=tcp|udp`. TCP/Cubic bleibt Default.
UDP verwendet dieselben kontinuierlichen OnOff-Quellen, PacketSinks,
1472 Anwendungsbytes, angebotene Rate je STA und Messfenster. Nur im TCP-Modus
werden TCP-Sockettyp und Segmentgröße angewandt; UDP ignoriert `tcpVariant`.
`config.txt` dokumentiert Transport und Anwendungspaketgröße. Die native
Wi-Fi-ACK-/BlockAck-/BAR-Behandlung, EDCA, Aggregationsgrenzen, MIMO- und
Fehlermodelle werden nicht verändert.

Der SU-Monolith ergänzt bei `mimoTrace=true` die vorhandenen passiven PPDU-,
PHY-, MAC- und Queuetraces. Bei SVD speichert `channel_snapshot.csv` die erste
adressierte normierte CFR je Sender/Kanalbreite auf HE-Datentönen und die
physikalische skalare Empfangsleistung. Dies ist kein Kanalverlauf bei
Bewegung. Die unabhängige NumPy-SVD und BER-Abbildung reproduzieren die
nativen effektiven SINRs; dieselben gerichteten Matrizen werden nicht als
bitgleich zwischen GPU-Prozessen vorausgesetzt.

Serielle ai1-Läufe im vorhandenen `sionna-venv` verwenden frische eigene Server
mit `RT_FAST=false`, Seed/Run 1, 20 MHz, 20 dBm Gesamtleistung, NF 7 dB und
unveränderte statische Apartmentpositionen. Das Messfenster ist 1–10 s. Die
SU-Konfiguration bleibt SVD/LDPC mit einer Arrayzeile und 10000 Mbit/s Last.
Die TCP-Referenzen reproduzieren die gespeicherten SU-Antennenergebnisse.

| SU-Fall | TCP Mbit/s | UDP Mbit/s | TCP / UDP in 8–10 s |
|---|---:|---:|---:|
| 4×4 | 140,220757 | 165,789070 | 229,107968 / 273,544704 |
| 8×8 | 143,448690 | 166,663111 | 151,810304 / 175,703808 |

Im MU-Paar bleiben 2×4 AP-Ports, eine Antenne/NSS je STA, 600 Mbit/s je STA,
reziproker HE-Uplink sowie adaptive Gruppen und ideale MU-Raten unverändert.
Bei einem STA steigen TCP/UDP von 82,322091 auf 94,597916 Mbit/s; bei
acht STAs von 202,750009 auf 405,179449 Mbit/s. Im Acht-STA-Paar steigen
Entscheidungen mit acht bereiten Nutzern von 132 auf 1495, tatsächliche
Acht-Nutzer-PPDUs von 14 auf 538. Die UDP-Schedulerbeobachtungen enthalten
keine leeren Nutzerqueues, gegenüber 2912 unter TCP. Diese Beobachtungen sind
Abtastungen an Entscheidungen, keine Zeitanteile. Wi-Fi-ACKs, BlockAcks und
BAR-Polls bleiben aktiv; das separate BAR-Zeitbudgetproblem ist unverändert.

Die exakten CSV-Werte und die gerundete Tabelle werden im Arbeitsbereich
`analysis/udp-throughput-20261110` geprüft. UDP allein beseitigt das
Antennenplateau nicht. Im kurzen 8×8-TCP- und UDP-Lauf sendet der AP nur MCS 0
und 3; MCS 7 wird nicht erprobt. Die 4×4-TCP-Verbindung erreicht MCS 7 erstmals
bei Anwendungsdaten um 6,476 s. Mit sechs SVD-Streams besitzt der 8×8-Kanal
für MCS 7 etwa 37,35 dB effektive SINR, gegenüber 29,21 dB bei 4×4/NSS 4.
Seine numerisch acht Moden sind unterschiedlich stark; der schwache achte
Modus erklärt jedoch nicht die fehlenden MCS-7-Proben bei sechs Streams.

Native Minstrel-Proben warten `16 + 2 * averageAmpduLength`; bei rund
41–42 MPDUs sind das etwa 98–100 Auswahlgelegenheiten. Die Zahl unterstützter
20-MHz-NSS/GI-Gruppen verdoppelt sich von zwölf auf 24. Zusätzlich benutzt die
Durchsatzrangfolge die 1200-Byte-First-MPDU-Zeit statt einer beobachteten
A-MPDU-/Austauschzeit. Ein separater nativer Dauercrosscheck zeigt bei MCS 3
130,602 µs für NSS 6 und 134,951 µs für NSS 8 in diesem Score; eine
64286-Byte-HE-PPDU benötigt dagegen 2586,4 beziehungsweise 1976,8 µs.
Auch bei MCS 7 bevorzugt der Score NSS 4 gegenüber NSS 6, während die große
Aggregation NSS 6 begünstigt. Diese Studie verändert den Controller nicht.
Die vorliegende neunsekündige Antennenkurve ist deshalb keine reine
räumliche Kapazitätskurve. Eine längere Trainingsphase und eine gemeinsame
aggregationsbewusste NSS-/MCS-Auswahl bleiben getrennte Folgeschritte.
Für Training müssen Nutzdaten früh beginnen und spätere CSV-Intervalle
bewertet werden; ein späterer `trafficStartSeconds` verschiebt Verkehr und
Messbeginn gemeinsam und trainiert Minstrel nicht mit Nutzdaten.

Auf derselben 8×8-Geometrie liefern feste UDP-Kontrollen mit NSS 4/MCS 7
283,702158 Mbit/s, mit NSS 6/MCS 7 394,489458 Mbit/s und mit NSS 8/MCS 3
229,184512 Mbit/s. Die sechs Streams bei MCS 7 übertreffen den adaptiven
8×8-UDP-Lauf damit um 136,70 Prozent. Diese Kontrollen umgehen Exploration
und den First-MPDU-Score; sie suchen nicht das globale Optimum. Die drei
serverfreien Transportregressionen und alle elf akzeptierten Live-Läufe
bestehen. SU-Durchsatz- und Summary-CSVs stimmen bytegenau mit den gespeicherten
Antennenreferenzen überein; bei acht MU-STAs zusätzlich auch MU-Summary und
Gruppengrößen mit der reziproken HE-Referenz. Nach Abschluss wurden keine
Sionna-Serverprozesse mehr gefunden; der GPU-Verbrauch auf ai1 fällt auf den
ursprünglichen Wert von 5869 MiB zurück.

Die Arbeitsbereichsstudie enthält Transportpaare, feste NSS-/MCS-Kontrollen,
tatsächliche MU-Gruppen, Rohdaten, Quell-/Binärhashes, Offlineprüfung und
reproduzierbare Plots. Eigene Server werden nach jedem Lauf und bei Fehlern
beendet. Ausführbare Befehle und Diagnosegrenzen stehen unter
`examples/performance-sionna-transport-comparison.md`.

### 7.20 Teilphase 6.1: PHY-Wirkung des MU-Beispiels

Stand 27. November 2026, Basis `9f49ce9`. Umfang und Abnahme stehen im
[Verbesserungsplan](mu-mimo-improvement-plan-2026-11-19.md), Teilphase 6.1;
der Prüfvertrag steht im Modelldokument, Abschnitt 7.1. Geändert sind nur
`examples/ns3_wifi_mumimo.cc` und `test/sionna-example-mumimo.reflog`; ns-3
und die Bibliothek sind unverändert.

**Bestätigung vor der Korrektur.** Das Beispiel erhielt zuerst die neue
Zählung (adressierte QoS-Nutzlasten über `RxOk`/`RxError`, PPDU-Zuordnung,
Mittelwerte, `rx_power_dBm` aus `SignalArrival`) und lief einmal mit der alten
Verdrahtung (`ConstantSpectrumPropagationLossModel` 60 dB vor dem Adapter).
Die PHY empfing in allen 32 Nutzerzeilen −60,023807 dBm, also 0 dBm minus
60 dB minus 0,024 dB Spektralmaske außerhalb des Kanals, unabhängig von
Verfahren, Kanal und CSI-Zeit. Die mittlere Modell-PER lag zugleich zwischen 0
und 1, die SU-SINR bei 96,976 dB, und keine Nutzlast schlug fehl. Damit ist
bestätigt, dass ns-3.40 die PSD des Adapters verwirft (Modelldokument,
Abschnitt 6.8). Eine zweite Ursache: Das alte Beispiel zählte nur
`PhyRxDrop`, ns-3.40 meldet Nutzlastfehler aber über `RxError`. Außerdem
zählte es bei SU auch mitgehörte PPDUs (3145 statt 1573 Versuche) und
berichtete den letzten Wert, für Nutzer 2 also eine mitgehörte PPDU mit
`model_PER=1` und SINR 0.

**Korrektur.** Der Pfadverlust ist jetzt ein `MatrixPropagationLossModel`
mit 60 dB Standardverlust; der Adapter ist das einzige Spectrummodell. Lauf
`ns3_wifi_mumimo --eesmBetaLinear=2 --rzfAlpha=0.25 --verify=1` (MCS 5,
Seed 7):

| Verfahren | Kanal | CSI | SINR dB (N1/N2) | Modell-PER (N1/N2) | PHY-PER (N1/N2) | $P_\mathrm{rx}$ N1 dBm | Goodput je Airtime-s Mbit/s |
|---|---|---|---:|---:|---:|---:|---:|
| SU-MRT | orth. | aktuell | 36,976 / 36,976 | 0 / 0 | 0 / 0 | −57,01 | 49,59 |
| fest | orth. | aktuell | 0,72 / 0,70 | 0,875 / 0,876 | 0,874 / 0,876 | −74,79 | 9,09 |
| ZF | orth. | aktuell | 33,91 / 33,91 | 0 / 0 | 0 / 0 | −60,02 | 75,23 |
| RZF | orth. | aktuell | 33,91 / 33,91 | 0 / 0 | 0 / 0 | −60,02 | 75,23 |
| ZF | orth. | gealtert | 9,13 / 9,12 | 0,994 / 0,995 | 0,997 / 0,996 | −79,03 | 0,26 |
| RZF | orth. | gealtert | 9,13 / 9,11 | 0,994 / 0,994 | 0,992 / 0,995 | −79,03 | 0,47 |
| SU-MRT | korr. | aktuell | 36,976 / 36,976 | 0 / 0 | 0 / 0 | −57,01 | 49,57 |
| fest | korr. | aktuell | 0,63 / −0,91 | 0,877 / 0,908 | 0,877 / 0,910 | −74,91 | 7,72 |
| ZF | korr. | aktuell | 13,91 / 13,90 | 0,9994 / 1 | 0,9994 / 1 | −77,45 | 0,02 |
| RZF | korr. | aktuell | 0,73 / 0,71 | 0,9994 / 1 | 0,9994 / 1 | −80,65 | 0,02 |
| ZF | korr. | gealtert | −3,36 / 2,22 | 0,9994 / 1 | 0,9994 / 1 | −80,79 | 0,02 |
| RZF | korr. | gealtert | −4,65 / 6,53 | 0,9994 / 1 | 0,9994 / 1 | −80,81 | 0,02 |

SU-MRT mit gealterter CSI entspricht der aktuellen CSI, weil der SU-Fallback
perfekte aktuelle CSI verwendet (Modelldokument, Abschnitt 8). Seit Teilphase 6.5
verwendet der SU-Fallback CSI zum Zeitpunkt $t_\mathrm{csi}$ (Abschnitt 7.25). Abnahme:

- Alle 12 geprüften Nutzer liegen im 99-%-Binomialbereich, die 20 ungeprüften
  ebenfalls, zum Beispiel fest/orthogonal/aktuell Nutzer 1 mit 1524 Fehlern
  bei einem Bereich von 1490 bis 1561.
- SU-MRT-SINR 36,976285 dB auf beiden Kanälen für beide Nutzer, gleich
  $10\log_{10}(2\rho)$ innerhalb $10^{-6}$ dB. Der Plan nannte gerundet 37,0 dB.
- Die bisherigen Prüfungen bestehen weiter, unter anderem ZF gegenüber SU mit
  75,23/49,59 = 1,52 ≥ 1,5. Ausgabe: `validation=passed … per_checked_users=12
  per_check=passed su_mrt_SINR=passed legacy_checks=passed`.
- RZF auf dem korrelierten Kanal mit aktueller CSI zeigt die vorhergesagten
  Fehler; die Goodputs unterscheiden sich jetzt dort, wo das Modell es
  vorhersagt.

In jedem MU-Lauf erhält Nutzer 1 zu Beginn genau eine SU-PPDU (Modell-PER 0),
daher 0,9994 statt 1. SU/korreliert/aktuell Nutzer 1 hat eine adressierte
`PhyRxDrop`-Verwerfung; sie gehört nicht zur Modell-PER, ihre Ursache wurde
nicht untersucht. Die geprüften Fälle liegen bei MCS 5 alle bei einer
Modell-PER von nahezu 0 oder 1; den Zwischenbereich belegen nur die
ungeprüften Fälle mit festem Precoder.

**Umgebung und Tests.** Seit `c4233bb` verlangt das Modul eine
Protobuf-CMake-Konfiguration, die Ubuntus `libprotobuf-dev` 3.21 nicht
liefert; lokal war seit dem 28. Oktober kein Build möglich. In das lokale
`sionna-venv` wurden `libprotobuf` 6.33.5 und `libabseil` 20260107.0 aus
`pkgs/main` installiert, wie auf ai1; `openssl` wurde auf 3.0.19
zurückgesetzt, nachdem conda es mitaktualisiert hatte. Der CMake-Cache erhielt
`CMAKE_PREFIX_PATH` und `Protobuf_DIR` auf diese Umgebung (Modelldokument,
Abschnitt 9). Gebaut und ausgeführt wurde lokal auf ns-3.40 (8 Kerne).
Vereinbarter Prüfumfang: ein Lauf vor der Korrektur, ein Lauf danach,
Neuerzeugung der Referenz mit `./test.py -s sionna-example-mumimo
--update-data` und ein normaler Lauf der Suite; beide bestanden (1 von 1,
je 163 s), und die Referenz ist zeilengleich mit dem Lauf nach der Korrektur.
Weitere Suites
liefen nicht, weil nur das Beispiel und seine Referenz geändert sind. Das PDF
wurde erstmals mit pandoc und xelatex erzeugt
(`-f markdown+tex_math_single_backslash`); die bisherigen PDFs waren
Matplotlib-Renderings ohne Formelsatz.

### 7.21 Teilphase 6.2: standardkonformer MU-TxVector

Stand 27. November 2026. Der Scheduler setzt im HE-MU-TxVector das
Guard-Intervall aus `HeConfiguration` (bisher im `IDEAL_CSI`-Pfad fest 800 ns)
und LDPC, wenn AP und alle Gruppenmitglieder es unterstützen; dann sucht
`IDEAL_CSI` über HE-MCS 0–11. BCC bleibt auf HE-MCS 0–9 und die 242-Ton-RU
beschränkt. Auf größeren RUs sind Stationen ohne LDPC keine Kandidaten
(`bcc_ru_not_allowed`), und mit weniger als zwei Kandidaten sendet der AP SU.
Im MU-Performanzbeispiel steuert `ldpc` SU und MU; `config.txt` nennt
`suCoding`, `muCoding` und `maxHeMcs`, fester MCS bis 11 ist mit LDPC erlaubt,
und ohne LDPC oberhalb von 20 MHz erscheint eine Warnung.

Neuer Testfall in `dl-mu-mimo-runtime`: echter AP mit zwei Antennen und zwei
Stationen, feste flache CFR, 60 dB, `IDEAL_CSI`, ZF. Die erste HE-MU-PPDU ist
bei 40, 80 und 160 MHz LDPC mit MCS ≤ 11, bei 40 MHz ohne LDPC wird keine
MU-PPDU gesendet und das Ergebnis `bcc_ru_not_allowed` gemeldet, bei 20 MHz
übernimmt der TxVector 1600 und 3200 ns GI mit BCC und MCS ≤ 9. Die Suite
bestand mit vier Fällen in 0,4 s. Die Bytegleichheit der MU-Referenz bei BCC
und 800 ns prüft der gemeinsame Abschlusslauf (Abschnitt 7.25).

### 7.22 Teilphase 6.3: Scheduler als ns-3-Objekt, Standardprovider

Stand 27. November 2026. Der Downlink-Scheduler liegt als
`SionnaDlMuMimoScheduler` in `model/sionna-dl-mu-mimo-scheduler.{h,cc}` mit
TypeId, den Attributen `Scheduling` und `RateControl`, den nur lesbaren
Zählern `MuPpdus` und `RejectedGroups` und der Tracequelle `Decision`. Die
zugehörigen Typen (Policy, Ratenquelle, Bindung, Entscheidung) wandern in
seinen Header; `sionna-mimo-helper.h` bindet ihn ein, die Helper-API bleibt
unverändert. Bewertung $S$ und MCS-Suche sind die freien Funktionen
`SionnaRateScore` und `SionnaSearchMcs` mit unveränderter Rechenreihenfolge.
`SionnaMimoHelper::CreateCacheSnapshotProvider` ersetzt den eigenen Provider
des MU-Performanzbeispiels und übernimmt die Empfangsarray-Identität aus der
Konfiguration statt fest `dipole`; die Identität dient nur dem
Konsistenzvergleich zwischen CSI- und Übertragungssnapshot.

Beim Umbau zeigte sich ein vorhandener Fehler: `MultiUserScheduler` setzt
`m_linkId` erst beim ersten Kanalzugriff, der `IDEAL_CSI`-Pfad las ihn aber bei
jeder AP-PPDU, auch bei Beacons. Der Wert war zuvor zufällig null; im neuen
Objekt löste er eine Assertion in `WifiMac::GetLink` aus. Der Konstruktor setzt
jetzt Link 0, der für einen HE-AP ohne MLO ohnehin gilt.

Tests auf ai1 (Kopie unter `~/ns3sionna-phase6`, ns-3.40, 64 Kerne):
`dl-mu-mimo-runtime` mit dem neuen Attributfall und Zähler-/Tracekontrollen im
Schedulerlauf, `sionna` mit dem neuen Providerfall über den
REQ/REP-Testpeer (Nutzer, Verlust, CFR, Identität, Einfrieren, Ablehnung
nicht aktueller CSI und falscher Raster) bestanden. Die Bytegleichheit von
`ns3_wifi_mumimo`, der ExampleAsTest-Referenzen und der CSVs eines kurzen
MU-Performanzlaufs prüft der gemeinsame Abschlusslauf (Abschnitt 7.25).

### 7.23 Korrektur: LDPC-Codierung am HE-Empfänger

Stand 27. November 2026. Gefunden mit der PER-Prüfung der Teilphase 6.4: Auf
einer festen 4×4-CFR sagte die Ratenwahl für NSS 2, MCS 8, LDPC und
1500 Byte eine PER von 0,0086 voraus, der Adapter meldete für dieselbe
effektive SINR von 22,1 dB aber 0,898. Ursache ist `HePpdu` in ns-3.40:
`SetHeSigHeader` speichert keine Codierung, und `WifiPhy::Send` ruft
`ResetTxVector()` auf, damit der Empfänger den TxVector aus den SIG-Feldern
rekonstruiert. Der rekonstruierte TxVector ist deshalb immer BCC. Adapter und
PHY bewerteten so beide BCC, konsistent untereinander, aber nicht mit der
gesendeten Codierung.

`patches/ns-3.40-he-sig-coding.patch` ergänzt `HeSuSigHeader` und
`HeMuSigHeader` um ein Feld `m_coding` (0 BCC, 1 LDPC), setzt es aus
`txVector.IsLdpc()` und stellt es in `SetTxVectorFromPhyHeaders` wieder her.
802.11ax signalisiert die Codierung bei SU in HE-SIG-A und bei MU je Nutzer in
HE-SIG-B; da der ns-3.40-TxVector nur ein Kennzeichen führt, trägt der
MU-Header einen gemeinsamen Wert. Neuer Testfall in `dl-mu-mimo-runtime`:
HE-SU- und HE-MU-PPDUs behalten nach `ResetTxVector()` BCC beziehungsweise
LDPC. Mit dem Patch besteht die PER-Prüfung der Teilphase 6.4 (Abschnitt
7.24). Ergebnisse früherer Läufe mit `ldpc=true` gelten als BCC-Ergebnisse
(Korrekturen am Anfang dieses Protokolls).

### 7.24 Teilphase 6.4: gleiche Ratenwahlklasse für SU und MU

Stand 27. November 2026. Neu ist `SionnaIdealRateWifiManager`
(Modelldokument, Abschnitt 5.24). Er bewertet je Datenrahmen alle zulässigen
Paare (NSS, MCS) mit `CalculateMimoRx` des Adapters, dem Precoder der
Laufzeit und der Empfangsleistung des HE-SU-Pfads und wählt das Maximum der
gemeinsamen Bewertung `SionnaRateScore`. Beide Performanzbeispiele kennen
`rateAdaptation=ideal`; die Runner setzen mit `RATE_CONTROL=ideal|minstrel`
SU- und MU-Ratenwahl gemeinsam. Ohne `RATE_CONTROL` bleiben die bisherigen
Standards unverändert. Im MU-Beispiel melden Stationen HE-MCS 0–11, wenn
`ldpc=true` gilt, sonst wie bisher 0–9.

Neue Suite `sionna-ideal-rate`, auf ai1 bestanden:

- Analytisch, 4×4, 20 MHz, −40 dBm: Der Rang-1-Kanal wählt NSS 1, der
  Einheitsdiagonalkanal NSS 4; beide Wahlen gleichen einem unabhängigen
  vollständigen Argmax von $S$ über 4 NSS und 12 LDPC-MCS.
- Gesättigter Lauf auf fester CFR $\mathrm{diag}(1{,}6;\,1{,}3;\,0{,}8;\,0{,}3)$,
  72 dB, LDPC, 1500-Byte-PSDUs: Alle Datenrahmen verwenden dasselbe Paar
  (NSS 2, MCS 8), gleich dem Offline-Argmax, und die empirische PER liegt im
  99-%-Binomialbereich der Modell-PER (Prüfung wie in Teilphase 6.1).

Der erste Lauf dieser PER-Prüfung schlug fehl und führte zur Korrektur in
Abschnitt 7.23: Ohne den Codierungspatch dekodierte der Empfänger BCC. Ob
`RATE_CONTROL=minstrel` die bisherigen Ergebnisse bytegleich reproduziert,
prüft der gemeinsame Abschlusslauf (Abschnitt 7.25).

### 7.25 Teilphase 6.5 und gemeinsamer Abschlusslauf 6.2–6.5

Stand 27. November 2026. Der Spectrumadapter hält MU-Zustand,
Übertragungssnapshot und HE-SU-Precoder je Sender-Node-ID
(Modelldokument, Abschnitt 5.15). Die Aufrufe ohne Node-ID bleiben
gültig: Der Precoder ohne Node-ID ist der Standard für alle Sender ohne
eigenen, `Set…` von Snapshot und MU-Zustand ersetzt nur den Eintrag des AP
des Snapshots. Der Scheduler setzt seinen SU-Precoder mit der Node-ID des AP
und berechnet MRT für den SU-Fallback aus dem CSI-Snapshot zum Zeitpunkt
$t_\mathrm{csi}$; der Empfang läuft über den Übertragungskanal zum Zeitpunkt
$t_\mathrm{tx}$. Mit aktueller CSI ist beides identisch.

Neue Tests, auf ai1 bestanden:

- `sionna`: Zwei APs auf einem Kanal. AP A hat eine orthogonale, AP B eine
  korrelierte Gruppe, installiert in dieser Reihenfolge. A's adressierte
  Nutzer erhalten die orthogonale, B's die korrelierte SINR; B's Stationen
  hören A's PPDU mit A's physischem Kanal (Leistungsverhältnis −6,02 dB bei
  Portgewinnen 0,25 und 1). Vor 6.5 hätte B's Installation A's Zustand und
  Kanäle ersetzt.
- `dl-mu-mimo-runtime`: SU-Round-Robin auf $h(t)=[1, e^{j2\pi 25\,\mathrm{Hz}\,t}]$.
  Mit 2 ms Rückmeldeverzögerung liegt jede adressierte SU-SINR auf
  $10\log_{10}(2\rho\cos^2(\pi f d)) = 36{,}8687$ dB, ohne Verzögerung auf
  36,976285 dB, jeweils innerhalb $10^{-6}$ dB.

**Gemeinsamer Abschlusslauf.** Auf ai1 (Kopie `~/ns3sionna-phase6`, ns-3.40,
`sionna-venv`, H100) bestanden alle Suites des Prüfumfangs: `sionna`,
`dl-mu-mimo-ru`, `he-dl-mu-spectrum-ru`, `dl-mu-mimo-runtime`, `ul-mu-mimo`,
`he-ul-mu-mimo-phy-adapter`, `he-effective-sinr-mapping`,
`sionna-mimo-csi-feedback`, `sionna-ideal-rate`, die fünf SU- und
Helper-ExampleAsTest-Referenzen bytegleich sowie wegen des Kernpatches die
ns-3-Suites `wifi-error-rate-models`, `wifi-primary-channels`,
`wifi-spectrum-wifi-phy`, `wifi-mac-ofdma`, `wifi-phy-mu-mimo`,
`wifi-devices-tx-duration`, `wifi-phy-ofdma`, `wifi-phy-reception` und
`wifi-txop`. Die Python-Vertragstests liefen nicht, weil kein Python-Code
geändert wurde.

`sionna-example-mumimo`: Alle Zeilen mit aktueller CSI sind bytegleich; die
Prüfungen aus 6.1 bestehen. Die Zeilen mit gealterter CSI ändern sich, weil
der SU-Fallback jetzt gealterte CSI verwendet: SU-MRT sinkt von 36,98 dB auf
36,35–36,36 dB. In den MU-Läufen mit gealterter CSI ändern die
SU-Fallback-PPDUs ihre Ergebnisse und damit den Zufallspfad, etwa ZF/orthogonal
0,26 auf 0,41 Mbit/s je Airtime-Sekunde. Die Referenz wurde neu erzeugt.

Kurze Performanzläufe (2 s, Verkehr ab 1 s, eigener frischer Sionna-Server je
Lauf, `RT_FAST`): Zwei Läufe desselben Binärstands sind in acht von elf CSVs
bytegleich. `computationtime.csv` enthält Rechenzeiten; `mimo_rx_results.csv`
und `mu_rx_results.csv` weichen durch GPU-Raytracing zwischen Prozessen ab,
SINR um höchstens 1,2·10⁻⁶ relativ und die numerisch verschwindende
Inter-User-Interferenz unter 10⁻³⁰. Vergleich vor 6.3 (Stand `6918dee`) und
nach 6.5:

| Lauf | Bytegleiche CSVs | SINR-CSVs |
|---|---|---|
| MU, Standard (adaptiv, `IDEAL_CSI`, Minstrel-SU), 4 STAs | alle außer SINR | SINR ≤ 1,8·10⁻⁶ relativ |
| MU, `station-manager`/feste Gruppe gegen `RATE_CONTROL=minstrel` | alle außer SINR | SINR ≤ 5,4·10⁻⁷ relativ |
| SU, Minstrel, LDPC, 2 STAs (beide Stände mit Codierungspatch) | alle außer `mimo_rx_results` | SINR ≤ 1,0·10⁻⁶, PER ≤ 2,6·10⁻⁵ relativ (Wiederholung: 2,7·10⁻⁶) |

Durchsatz, MAC-Ereignisse, Scheduler-Entscheidungen, PPDUs und
Gruppengrößen sind damit unverändert; die SINR-Abweichungen liegen im
GPU-Rauschen, die PER-Abweichungen folgen ihm an steilen PER-Kurven. Für den
SU-Lauf wurde der Codierungspatch auch auf den alten Stand angewandt, weil das
SU-Beispiel mit Minstrel LDPC verlangt; ohne Patch weichen LDPC-Läufe
bestimmungsgemäß ab (Abschnitt 7.23). `RATE_CONTROL=ideal` lief für beide
Beispiele vollständig: MU mit MRT (4 STAs, 44,7 bis 51,6 Mbit/s je Station),
SU mit SVD und zwei Streams (63,0 und 71,9 Mbit/s). Dabei fiel ein Fehler
der Teilphase 6.4 auf: Das SU-Beispiel aggregiert Mobilität erst nach den
Geräten. Beide Beispiele lesen sie jetzt je Rahmen (Commit `75d2deb`).

Umgebung: Lokal war der Build für 6.3 nach einer Neukonfiguration zu langsam
(8 Kerne, vollständiger Neubau); Builds und Tests liefen deshalb auf ai1 in
einer eigenen Kopie, die aus dem lokalen Arbeitsbaum synchronisiert wurde.
Der Arbeitsbaum des Nutzers auf ai1 blieb unberührt; die Apartmentszene wurde
von dort nur gelesen.

### 7.26 Teilphase 6.8: SNR-gewichteter MMSE-Precoder

Stand 2. Dezember 2026. `DlMuMimoPrecodingMatrix::Mmse` berechnet RZF auf der
mit $\sqrt{\rho_u}$ gewichteten CFR mit $\alpha=U$ (Modelldokument,
Abschnitt 5.14). `DlMuMimoRuntimePrecoder::MMSE` holt $\rho_u$ über
`userReferenceSnr`; der Scheduler setzt diese Funktion auf sein Linkbudget,
das auch die `IDEAL_CSI`-Ratenwahl verwendet. Der MU-Monolith kennt
`precoding=mmse`. ZF und RZF sind unverändert.

Neue Prüfungen: `sionna` (`DlMuMimoMmseTest`) auf einem frequenzselektiven
Kanal mit zwei Nutzern, drei Sendeantennen und vier Tönen: gleiches
$\rho=40$ gleich RZF mit $\alpha=U/\rho$ innerhalb $10^{-12}$; $\rho=10^{12}$
gleich ZF innerhalb $10^{-9}$; $\rho_u=(1, 3)\cdot10^{-12}$: jede Spalte
parallel zu $h_u^H$ (Kosinus $1-10^{-9}$), Leistung $U$ je Ton; Wiederholung
koeffizientengleich; Ablehnung ungültiger $\rho_u$ (0, −1, ∞, NaN, fehlend,
doppelt, fremder Nutzer) und derselben Strukturfehler wie bei ZF/RZF.
`dl-mu-mimo-runtime`: Laufzeit-MMSE gleich der Fabrik mit den konfigurierten
SNRs; MMSE ohne SNR-Quelle oder mit $\alpha$ wird abgelehnt.
Testergebnisse: Abschnitt 7.28.

Vergleich auf demselben Kanal, unabhängig in NumPy gerechnet (SINR nach
`DlMuMimoLinkModel` mit Ein-Antennen-Empfänger, mittlere SINR je Nutzer über
die vier Töne, Summenrate $\sum_u\log_2(1+\mathrm{SINR}_u)$ gemittelt über
die Töne). RZF verwendet $\alpha=U/\bar\rho$ mit dem arithmetischen Mittel:

| $\rho_3$, $\rho_9$ | ZF: SINR, Summe | RZF: SINR, Summe | MMSE: SINR, Summe |
|---|---|---|---|
| 20 dB, 20 dB | 21,45/21,45 dB, 14,19 bit/s/Hz | 21,48/21,46 dB, 14,20 | 21,48/21,46 dB, 14,20 |
| 10 dB, 30 dB | 11,45/31,45 dB, 14,27 | 11,46/31,45 dB, 14,27 | 15,33/15,81 dB, 10,42 |
| 0 dB, 30 dB | 1,45/31,45 dB, 11,65 | 1,46/31,45 dB, 11,65 | 5,39/9,33 dB, 5,42 |

Bei gleichen SNRs fallen RZF und MMSE zusammen. Bei ungleichen SNRs gleicht
MMSE in dieser Form die SINRs an: Es gibt dem schwächeren Nutzer Leistung und
senkt hier die Summenrate. Eine Überlegenheit gegenüber ZF oder RZF wird nicht
behauptet. Zum Vergleich ergibt das Wiener-Filter auf der ungewichteten CFR
($\alpha=\sum_u 1/\rho_u$) 11,61/29,63 dB und 13,70 bit/s/Hz bei 10/30 dB;
es ist nicht implementiert.

### 7.27 Teilphase 6.6: komprimierte MU-Rückmeldung

Stand 2. Dezember 2026. Mit `QUANTIZED_CHANNEL` gruppiert und präcodiert der AP
auf seiner Schätzung aus HE-MU-Rückmeldung: Givens-Winkel mit $(7,5)$ oder
$(9,7)$, 4-Bit-Delta-SNR, Tongruppierung $N_g$ 4 oder 16, Haltewert des
nächsten Feedbacktons (Modelldokument, Abschnitt 5.25). Die PHY rechnet weiter
auf dem wahren Kanal; die `IDEAL_CSI`-Raten kommen aus der Schätzung; der
SU-Fallback nutzt das SU-Codebook gleicher Auflösung. `PERFECT_CHANNEL` bleibt
unverändert.

**Korrektur der Givens-Reihenfolge.** Die bestehende Kodierung setzte das
Produkt der Rotationen als $G_{N,i}^T\cdots G_{i+1,i}^T$ zusammen, IEEE 802.11
Gl. 19-79 als $G_{i+1,i}^T\cdots G_{N,i}^T$. Kodierung und Rekonstruktion waren
untereinander konsistent, die Winkel aber für $N_\mathrm{tx}\geq3$ nicht die des
Standards: Für einen zufälligen 4×1-Vektor ergab eine Rekonstruktion nach dem
Standard aus den alten Winkeln einen Fehler von 0,21. Seit 6.6 folgen Kodierung
und Rekonstruktion dem Standard. Referenzen ändern sich nicht: Alle
ExampleAsTest-Läufe mit quantisierter SU-Rückmeldung verwenden zwei
Sendeantennen, für die beide Reihenfolgen gleich sind, und die bestehenden
Feedbacktests prüfen Hin- und Rückweg. Die Gleichung stammt aus der
Erinnerung an den Standardtext und ist noch nicht gegen das Dokument geprüft.

**Referenzdaten.** `tools/generate_mu_feedback_reference.py` (NumPy, eigene
Implementierung von Gl. 19-79, nächster Codebookwert) erzeugt
`data/he_mu_feedback_angles.json` (je sechs Töne für $N_\mathrm{tx}=2,4,8$,
beide MU-Codebooks; das Skript prüft den Abstand jedes Winkels zur
Entscheidungsgrenze und die Rekonstruktion) und `data/he_feedback_tones.json`.
Die Tonliste ist **nicht unabhängig**: Sie stammt wie die C++-Tabelle aus der
Erinnerung an das Muster der IEEE-802.11ax-Tabelle und prüft nur die
Übertragung in den Code. Offener Punkt: Abgleich mit der Tabelle des Standards
durch jemanden mit Zugang.

Neue Prüfungen in `sionna-mimo-csi-feedback`: Tonlisten und Anzahlen
(64/20, 122/32, 250/64), Berichtsgröße
$N_s((N_\mathrm{tx}-1)(b_\phi+b_\psi)+4)+8$ für 20/40/80 MHz, $N_\mathrm{tx}=2,4,8$
und beide Codebooks; bitgenaue Winkelindizes gegen die NumPy-Referenz;
unquantisierte Rückmeldung mit $N_g=1$ ergibt dieselbe ZF-SINR wie perfekte CSI
(relativ $10^{-10}$); mittlere IUI über 20 feste frequenzselektive Kanäle
(drei Nutzer, vier Sendeantennen, 20 MHz) steigt weder von $(7,5)$ zu $(9,7)$
noch von $N_g=16$ zu $N_g=4$; Delta-SNR auf 1 dB gerundet und auf
$[-8,7]$ dB begrenzt. `dl-mu-mimo-runtime`: Precoder gleich ZF auf der Schätzung,
gespeicherter Snapshot gleich dem wahren Kanal, Ablehnung von SU-Codebook,
$N_g=2$, festem Precoder und Nicht-HE-Raster. Testergebnisse: Abschnitt 7.28.

### 7.28 Abschlusslauf 6.6 und 6.8

Stand 2. Dezember 2026, ai1 (Arbeitsbaum des Nutzers `~/ns-allinone-3.40/ns-3.40`,
Stand `2fc43d5`, `sionna-venv`). Bestanden, nacheinander ausgeführt:
`sionna-mimo-csi-feedback` (vier Fälle, davon zwei neu), `dl-mu-mimo-runtime`
(sieben Fälle), `sionna` (mit `DlMuMimoMmseTest`), `dl-mu-mimo-ru`,
`he-dl-mu-spectrum-ru`, `ul-mu-mimo`, `he-ul-mu-mimo-phy-adapter`,
`he-effective-sinr-mapping`, `sionna-ideal-rate` sowie die sechs
`sionna-example-*`-Suites. Deren Referenzen sind bytegleich, darunter
`sionna-example-mumimo` mit `PERFECT_CHANNEL` und die SU-Precoding-Läufe mit
grober quantisierter Rückmeldung bei zwei Sendeantennen: Die korrigierte
Givens-Reihenfolge ändert sie nicht. Die Python-Vertragstests liefen nicht,
weil kein Python-Code unter `model/ns3sionna` geändert wurde; das neue
Werkzeug prüft sich selbst (Rekonstruktion, Abstand zur Entscheidungsgrenze,
Tonanzahlen). Die ns-3-Kernsuites liefen nicht, weil sich kein Kernpatch
geändert hat.

Mittlere IUI relativ zur Nutzleistung mit ZF auf der Schätzung, über alle
Datentöne, drei Nutzer, vier Sendeantennen und 20 feste frequenzselektive
Kanäle mit sechs Pfaden (Ausgabe des Tests):

| Codebook | $N_g=16$ | $N_g=4$ |
|---|---|---|
| $(7,5)$ | 0,0230 (−16,4 dB) | 0,00302 (−25,2 dB) |
| $(9,7)$ | 0,0215 (−16,7 dB) | 0,00153 (−28,2 dB) |

Bei $N_g=16$ dominiert der über die Gruppe gehaltene Wert; die Winkelauflösung
wirkt erst bei $N_g=4$. Grob begrenzt das die SINR auf diesen Kanälen auf
16 bis 28 dB, unabhängig von der Sendeleistung.

Der geplante Live-Vergleich mit Raytracing (Apartment, zwei Stationen in den
Zonen 0 und 2, vier AP-Antennen, 20 dBm; perfekte, grobe und feine Rückmeldung
mit $N_g$ 4 und 16 sowie MMSE) lief nicht: Die GPU von ai1 war durch einen
anderen Nutzer belegt (99 % Auslastung, 72 GB), und der Nutzer hatte die Läufe
nur bei freiem Server freigegeben. Er bleibt offen.

Umgebung: Ein Build hing zweimal über 20 Minuten. Die Compiler warteten im
Zustand D auf eine Seite des vorkompilierten Headers
`cmake-cache/CMakeFiles/stdlib_pch_exec.dir/cmake_pch.hxx.gch` im NFS-Home.
Eine inhaltsgleiche Kopie (neuer Inode, gleiche Änderungszeit) und
`CCACHE_DISABLE=1` beheben das, ohne einen Neubau auszulösen.

### 7.29 Live-Vergleich mit Raytracing (6.6 und 6.8)

Stand 3. Dezember 2026, ai1, Stand `e7114dd`. Auf Wunsch des Nutzers lief der
Vergleich auf der weiterhin geteilten GPU (ein anderer Nutzer belegte 99 % und
72 GB; der Sionna-Server brauchte 4,6 GB, etwa 80 s je Lauf). Aufbau:
Apartment, AP $(-1;0{,}5;1{,}5)$ mit vier Antennen, Nutzer 1 in Zone 0
$(-2;1{,}5;1{,}6)$ (LoS, 1,4 m), Nutzer 2 in Zone 2 $(-4{,}5;1{,}3;1{,}6)$
(NLoS, 3,6 m), 20 dBm, 20 MHz, ideale Raten, gesättigtes UDP, 10 s. Gestartet
aus einer Kopie von `watchdog-mimo.sh` mit Einzelwerten unter `/tmp`; das
Skript im Repository blieb unverändert.

**Zwei Fehler, behoben in `e7114dd`.** (1) Die quantisierte Rückmeldung schloss
die Kanalbreite aus der Gittergröße. Das Sionna-Gitter ist aber dreimal so breit
wie die HE-FFT (768 Töne bei 20 MHz), also brach jeder Lauf mit $N_g$ 4/16 ab.
Die Breite ist jetzt explizit (`feedbackChannelWidthMhz`, vom Scheduler aus der
AP-PHY gesetzt), die Feedbacktöne liegen in der Gittermitte. (2) Der Helper
prüfte eine MMSE-Laufzeit, bevor der Scheduler ihre SNR-Quelle setzt, und lehnte
`precoding=mmse` ab. Neue Tests: Ein 768-Ton-Gitter liefert in seiner Mitte
genau die Schätzung des 256-Ton-Gitters; der Helper nimmt MMSE ohne SNR-Quelle
an. `sionna-mimo-csi-feedback` und `dl-mu-mimo-runtime` bestehen, die
IUI-Werte aus 7.27 sind unverändert.

Ergebnisse (absolute SNR sind wegen der offenen Backend-Abweichung nicht
belastbar; die Werte sind nur untereinander vergleichbar):

| Lauf | Goodput Nutzer 1/2/Summe (Mb/s) | MU-PPDUs | Median-SINR Nutzer 1/2 (dB) | mittlere PER |
|---|---|---|---|---|
| perfekt, ZF | 123,1/124,4/247,5 | 2240 | 56,8/44,9 | 0 |
| $(7,5)$, $N_g=16$ | 17,4/18,0/35,3 | 1787 | 30,8/33,3 | 0,52 |
| $(7,5)$, $N_g=4$ | 17,8/18,4/36,2 | 1778 | 32,1/33,7 | 0,50 |
| $(9,7)$, $N_g=16$ | 123,0/124,4/247,3 | 2240 | 37,5/38,3 | 0,004 |
| $(9,7)$, $N_g=4$ | 123,1/124,4/247,5 | 2240 | 41,5/40,8 | 0 |
| perfekt, MMSE | 123,1/124,4/247,5 | 2240 | 48,5/48,5 | 0 |

- Perfekt, fein und MMSE erreichen dieselbe Rate: Beide Nutzer senden durchweg
  mit MCS 11, der höchsten Stufe bei 20 MHz und einem Stream. Die
  SINR-Unterschiede zeigen sich hier nicht im Durchsatz.
- Die Rückmeldung kostet 12 bis 26 dB SINR. Die Reihenfolge stimmt mit 7.27
  überein (fein mit $N_g=4$ am besten, grob am schlechtesten), aber auf diesem
  kurzen Innenraumkanal ist die Winkelauflösung wichtiger als $N_g$.
- Grobe Rückmeldung bricht den Goodput um 86 % ein. Ein Wiederholungslauf mit
  `--muDiagnostics=true` (gleiche MAC-Ergebnisse) zeigt die gewählten MCS:
  Nutzer 2 erhält in allen 1787 MU-PPDUs MCS 11, verliert sie aber bei
  wahren 33 dB alle. Nutzer 1 erhält meist MCS 3 bis 6 (1191-mal MCS 3) obwohl
  31 bis 34 dB anliegen; nur seine 67 PPDUs mit MCS 10/11 gehen verloren
  (PER 0,037). Die `IDEAL_CSI`-Ratenwahl bewertet die Schätzung $\hat H$ und
  liegt mit grober Rückmeldung in beide Richtungen daneben. Warum sie Nutzer 1
  unterschätzt, ist nicht untersucht; dass seine MCS in der statischen Szene
  wechselt, passt zu den kleinen Schwankungen des GPU-Raytracings, die den
  groben Quantisierer über Entscheidungsgrenzen schieben.
- MMSE gleicht die SINR beider Nutzer an (48,5/48,5 dB statt 56,8/44,9 dB mit
  ZF), wie in 7.26.
- Die Spalten `FirstBin*` in `mu_rx_results.csv` liegen bei 768 Tönen im
  Schutzband (Ton $-384$). Mit quantisierter Rückmeldung zeigen sie den dort
  gehaltenen Randwert (IUI etwa $-5$ dB), nicht die IUI im Kanal.

### 7.30 Teilphase 6.7: Sounding-Sendezeit und CSI-Alter

Stand 3. Dezember 2026, ai1, Commits `e5d9f8b`, `77fbc5c`, `e8ef00c` und
`72741c4` (README). Modell: Abschnitt 5.26.

**Umsetzung.** ns-3.40 kann die Sequenz ohne Kernänderung nicht abbilden: Eine
Station ohne Uplink-BA-Vereinbarung beantwortet keinen BSRP-Trigger, der
Trigger belegt das Medium dann nicht. Entschieden mit dem Nutzer: Kernpatch
`ns-3.40-bsrp-qos-null.patch` (ein QoS-Null, TID 0, No Ack). Der Scheduler
sendet einen aufgefüllten BSRP-Trigger und eine gestreckte HE-TB-PPDU, die
zusammen $T_\mathrm{sound}$ belegen. Zwei Fehler fielen beim Testen auf: Der
Patch setzte No Ack zunächst nur im MAC-Header, `SendPsdu` liest die Politik aber
aus dem `WifiAcknowledgment`-Objekt (`NS_ASSERT` im ersten Testlauf; behoben in
`e8ef00c`). Im Monolithen ging `feedbackNg` für grobe/feine Rückmeldung ohne
Sounding verloren (vor jedem Lauf behoben in `77fbc5c`).

**Tests (ai1).**

- `sionna-mimo-csi-feedback`: $T_\mathrm{sound}$ stimmt für 2/4/8 Stationen
  bei 20/40/80 MHz mit der unabhängigen Python-Referenz überein (Toleranz 1 µs,
  gemessen exakt); ein Bericht über 5,5 ms wird abgelehnt.
- `dl-mu-mimo-runtime`, neuer Fall mit festem Kanal (zwei Stationen, zwei
  Antennen, 20 MHz, $T_s=10$ ms, 0,5 s gesättigter Verkehr): Die an der PHY
  gemessene Belegung vom BSRP-Trigger bis zum Ende der TB-PPDU liegt innerhalb
  1 % von $T_\mathrm{sound}/T_s$; jede HE-MU-PPDU nutzt die CSI vom Beginn des
  letzten abgeschlossenen Soundings.
- `sionna-example-mumimo` (Sounding aus): Referenzlog unverändert (113 s).
- ns-3-Kern mit Patch: `wifi-mac-ofdma`, `wifi-mlo`, `wifi-emlsr` bestehen.

**Live-Lauf.** Aufbau wie 7.29 (Apartment, AP $(-1;0{,}5;1{,}5)$ mit vier
Antennen, Nutzer 1 in Zone 0, Nutzer 2 in Zone 2, 20 dBm, 20 MHz, ideale Raten,
ZF, perfekte Rückmeldung, gesättigtes UDP), aber beide Stationen bewegen sich
mit 1 m/s (gleicher Seed in allen Läufen). Gestartet aus einer Kopie von
`watchdog-mimo.sh` unter `/tmp` mit Zeitlimit 10 min je Lauf. Ein Lauf über
10 s überschritt das Limit zweimal: Die geteilte GPU (anderer Nutzer 99 %)
brauchte etwa 3 s je Raytracing-Aufruf, bei etwa 70 Aufrufen je simulierter
Sekunde. Deshalb 2 s Simulationszeit mit Verkehr ab 0,5 s und `RT_FAST=true`
(Tiefe 3); die Läufe dauerten 266 bis 392 s. Werte nur untereinander
vergleichbar.

| $T_s$ | Goodput Nutzer 1/2/Summe (Mb/s) | MU-PPDUs | Median-SINR 1/2 (dB) | 10-%-SINR 1/2 (dB) | mittlere PER | CSI-Alter mittel/max (ms) | Soundings | Belegung |
|---|---|---|---|---|---|---|---|---|
| aus | 103,2/107,4/210,6 | 313 | 53,4/35,5 | 45,1/30,2 | 0,008 | 0/0 | – | – |
| 10 ms | 71,8/76,6/148,4 | 253 | 51,8/35,0 | 10,2/13,7 | 0,144 | 3,1/9,2 | 129 | 3,50 % |
| 50 ms | 35,6/40,8/76,4 | 250 | 15,3/19,4 | 3,5/1,1 | 0,571 | 21,1/47,7 | 29 | 0,79 % |
| 200 ms | 8,6/14,2/22,8 | 240 | 8,4/7,4 | – | 0,892 | 95,8/198,2 | 8 | 0,22 % |

Soundings und Belegung zählen im Verkehrsfenster 0,5 bis 2 s.

- Jedes Sounding belegt 407,0 µs, 1,8 µs weniger als das analytische
  $T_\mathrm{sound}=408{,}8$ µs (Rundung der Trigger-Auffüllung).
- Bei 10 ms fallen 129 statt 150 Soundings an: Hatte der Scheduler über einen
  Zeitpunkt hinaus keinen Kanalzugriff (lange MU-PPDUs, BAR nach Verlusten),
  fallen verpasste Zeitpunkte wie vorgesehen zusammen. Die Belegung entspricht
  $129\cdot407\ \mu\mathrm{s}/1{,}5\ \mathrm s$.
- Die Sendezeit kostet höchstens 3,5 %, das veraltete CSI dagegen 30 % (10 ms),
  64 % (50 ms) und 89 % (200 ms) des Goodputs. Die `IDEAL_CSI`-Ratenwahl
  bewertet den gesounderten Snapshot und sieht die wachsende
  Inter-User-Interferenz nicht.
- Bei 10 ms bleibt der Median der SINR fast gleich, das untere Zehntel fällt
  aber auf 10 bis 14 dB. Der Propagation-Cache hält den Kanal für seine
  Kohärenzzeit (hier 20 bis 36 ms) fest, der wahre Kanal ändert sich also in
  Stufen. Nur PPDUs mit einer Stufe zwischen Sounding und Sendung sehen
  veraltete CSI; das erklärt die PER von etwa 0,14 bei kaum verändertem Median.
  Das CSI-Alter wirkt damit in diesen Läufen gröber als in einem stetig
  veränderlichen Kanal.

### 7.31 Teilphase 6.9: Mehrantennen-Stationen im Downlink-MU

Stand 8. Dezember 2026, ai1, Commits `a796308` bis `41c536b`. Modell:
Abschnitt 5.27.

**Umsetzung.** Minimal, mit dem Nutzer entschieden: kein Schnitt der
Serverarrays und kein Empfangskombinierer. Der reziproke Stern bildet jeden
AP/STA-Kanal mit dem TX-Array am AP und dem RX-Array an der Station ab, AP und
Stationen dürfen also verschiedene Antennenzahlen haben. Jede Station erhält
einen Stream je Antenne; ZF, RZF und MMSE laufen auf den gestapelten Zeilen
aller Antennen. Beim Testen fielen drei Fehler auf, alle vor jedem Live-Lauf
behoben: Die Laufzeit prüfte NSS je Nutzer nicht mehr (NSS 2 bei einer Antenne
wurde angenommen; jetzt NSS $=N_r$, `ab196da`), `InstallDownlink` verlangte
noch Stationen mit einer Antenne (`66db931`), und der neue Schedulertest gab
Station 2 ein Nullelement im ersten Antennenpaar, über das Nicht-HE-Rahmen
laufen; ihre ADDBA-Anfrage kam nie an (Testkanal jetzt Hadamard-Zeilen,
`41c536b`).

**Tests (ai1).**

- `sionna`, `DlMuMimoZfRzfAnalyticalTest`: zwei Nutzer mit je zwei Antennen an
  vier AP-Antennen, $\bar H=I+cE_{02}$, $|c|=1$. ZF liefert für alle vier
  Streams $\mathrm{SINR}=\rho/5$ (Toleranz $10^{-9}\rho$) und
  Inter-User-Interferenz unter $10^{-10}$; MMSE bei gleicher SNR gleicht RZF mit
  $\alpha=S/\rho=4/\rho$ auf $10^{-12}$.
- `sionna`, Helpervalidierung: zwei Stationen mit zwei Antennen an vier
  AP-Antennen werden angenommen; abgelehnt werden sechs Streams an vier
  Antennen, `maxNss` $\neq N_r$, fünf Streams je MU-Nutzer, komprimierte
  Rückmeldung und Sounding mit $N_r=2$. Geprüft wird die Ablehnung, nicht der
  Meldungstext.
- `dl-mu-mimo-runtime`, `DlMuMimoSchedulerTxVectorTest`, neuer Lauf: vier
  AP-Antennen, zwei Stationen mit je zwei Antennen, 20 MHz, `IDEAL_CSI`, ZF.
  Die erste HE-MU-PPDU trägt beide Stationen mit je $N_\mathrm{SS}=2$. Die
  Ablehnung von NSS 2 bei einer Antenne besteht weiter.
- `sionna-example-mumimo` (Stationen mit einer Antenne): Referenzlog
  unverändert (113 s), die Rechnung mit $N_r=1$ ist also unverändert.

Nicht gelaufen: der Live-Vergleich von MU- und SU-Monolith mit einer Station
(Plan 6.9) und ein Live-Lauf mit `--test_scenario=2`; beide brauchen
Raytracing auf ai1 und warten auf die Freigabe. Der Watchdog wurde nur mit
`--dry-run` geprüft (`STA_ANTENNAS=(1 2)`, Laufnamen `..._1STA2_...`,
übersprungene unzulässige Kombinationen).
