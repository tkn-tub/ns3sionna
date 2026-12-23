# ns3sionna: MIMO-Abstraktionsmodell für IEEE 802.11ax

Stand: 4. Dezember 2026 · Arbeitszweig `feature/su-mimo-minimal` · Basis
ns-3.40 und ns3sionna c896b858

Dieses Dokument beschreibt den **aktuellen** Modellvertrag: Datenfluss,
Gleichungen, API, Prüfumfang, Grenzen und Ausführung. Datierte Zwischenstände
stehen nicht mehr hier, sondern in den folgenden Dokumenten:

- [Entwicklungs- und Validierungsprotokoll](mimo-entwicklung-und-validierung.md):
  Entwicklungsplan der Phasen 0–5 mit Abnahmekriterien und Erfüllungsvermerken
  sowie alle datierten Validierungsläufe (die früheren Abschnitte 3 und 7).
- [Phase-5-Messvertrag](phase5-messvertrag.md): Kalibrier-, Studien-,
  Cache-/IPC- und Reproduzierbarkeitswerkzeuge (der frühere Abschnitt 5.19).
- [MU-MIMO-Verbesserungsplan](mu-mimo-improvement-plan-2026-11-19.md):
  Phase 6; die Teilphasen 6.1 bis 6.9 sind abgeschlossen, 6.10 und 6.11
  geplant.

## 1. Ziel, Abgrenzung und aktueller Stand

Sionna RT berechnet ausschließlich die komplexe, frequenzselektive
Kanalübertragungsfunktion (CFR)
$H[k]\in\mathbb{C}^{N_\mathrm{rx}\times N_\mathrm{tx}}$ je gerichteter
Verbindung sowie deren skalaren Wideband-Pfadverlust. Precoding, Detektion,
Post-Processing-SINR, Effective-SINR, PER, MU-Gruppierung und MU-Ratenwahl
werden ausschließlich in ns-3 berechnet. Die Kopplung an `SpectrumWifiPhy`
bleibt skalar: Nach der matrixwertigen Rechnung erhält jeder Empfänger eine
äquivalente Empfangs-PSD, deren SINR ohne zusätzliche Interferenz genau der
berechneten effektiven SINR entspricht (Abschnitt 5.8).

Datenfluss:

    Sionna RT (Python-Server) --ZMQ/Protobuf--> SionnaPropagationCache
        (MimoChannelMatrix, Wideband-Verlust)
      --> SionnaSpectrumPropagationLossModel
        (Precoding, Detektor, Effective-SINR, äquivalente PSD)
      --> SpectrumWifiPhy / InterferenceHelper / ErrorRateModel

Konfiguriert wird über `SionnaMimoHelper` (Abschnitt 6). Downlink-MU-MIMO
installiert zusätzlich `SionnaMimoHelper::InstallDownlink` einen
`MultiUserScheduler` am AP (Abschnitte 5.22 und 6.8).

### 1.1 Funktionsumfang

"E2E" bedeutet: im normalen ns-3-Simulationsablauf mit echten PPDUs nutzbar.
"API" bedeutet: als wertbasierte Funktion oder Adapter vorhanden und getestet,
aber nicht automatisch in den Simulationsablauf eingebunden.

| Funktion | Stand | Abschnitt |
| --- | --- | --- |
| SISO (allgemeine BER-Abbildung oder explizit `LEGACY_SISO`) | E2E | 5.3, 5.8, 5.20 |
| SU Open-Loop Spatial Multiplexing mit linearem MMSE | E2E | 5.1, 5.2 |
| Festes Precoding $W[k]$, MRT, SVD, räumliche Wasserfüllung | E2E über Helper | 5.9–5.11 |
| Quantisiertes HE-/EHT-SU-Feedback, CSI-Alterung | E2E mit explizit übergebener CSI, ohne Sounding | 5.12 |
| DL MU-MIMO mit festem, ZF-, RZF- oder SNR-gewichtetem MMSE-Precoder | E2E über `InstallDownlink` | 5.13–5.16, 5.22 |
| DL MU adaptive Gruppierung und ideale Ratenwahl | E2E, Default im MU-Performanzbeispiel | 5.22 |
| DL MU komprimierte HE-MU-Rückmeldung (Codebooks (7,5)/(9,7), $N_g$ 4/16) | E2E, optional | 5.25 |
| DL MU periodisches Sounding: Sendezeit und CSI-Alter | E2E, optional, ohne NDPA-/NDP-Rahmen | 5.26 |
| DL MU mit Mehrantennen-Stationen, ein Stream je Stationsantenne | E2E, perfekte Rückmeldung ohne Sounding | 5.27 |
| UL MU-MIMO (gemeinsame ZF-/MMSE-Detektion, HE-TB) | API und Adapter, kein Trigger-Scheduler | 5.17, 5.18 |
| Reziproker HE-Rückkanal | E2E, optional | 5.21 |
| Effective-SINR: mittlere uncodierte BER (Default), EESM (explizit) | E2E | 5.6, 5.20 |
| EHT-PPDUs | nicht unterstützt, werden abgelehnt | – |

### 1.2 Zentrale Annahmen

Diese Annahmen gelten für alle Ergebnisse des Modells; die vollständige Liste
der Grenzen steht in Abschnitt 8.

- Perfekte Kanalkenntnis am Empfänger, ideale Zeit- und Frequenzsynchronisation.
- Downlink-MU verwendet standardmäßig die perfekte, unquantisierte CFR als
  Rückmeldung; die komprimierte HE-MU-Rückmeldung ist optional (Abschnitt
  5.25). Ohne Sounding liefert der Live-Sionna-Provider des
  MU-Performanzbeispiels CSI zum Sendezeitpunkt.
- Sounding ist standardmäßig aus und belegt dann keine Sendezeit. Mit
  `soundingInterval` belegt eine periodische Sequenz die analytische Dauer von
  NDPA, NDP, Trigger und Berichten, und MU-PPDUs verwenden die CSI vom Beginn
  des letzten Soundings (Abschnitt 5.26).
- Alle MU-Stationen eines Laufs haben dieselbe Antennenzahl $N_r\leq4$ und
  einen Stream je Antenne (Abschnitt 5.27); der MU-Scheduler nutzt
  die Vollband-RU, LDPC mit HE-MCS 0–11, wenn AP und alle Gruppenmitglieder es
  unterstützen, sonst BCC mit HE-MCS 0–9 und nur auf der 242-Ton-RU (20 MHz).
- Die ideale MU-Ratenwahl (`IDEAL_CSI`) kennt Kanal, Empfangsgewinn und
  Fehlermodell der Empfänger.
- Externe Interferenz wirkt skalar nach der Detektion.

Ergebnisse des Downlink-MU-Pfads sind deshalb obere Schranken für reale
802.11ax-Systeme.

## 2. Reproduzierbare Ausgangsbasis

Referenzplattform, CPU-only:

- Ubuntu 24.04, GCC 13.3, CMake 3.28
- ns-3.40 mit Tests und Beispielen sowie vier beim Konfigurieren angewendeten
  Integrationspatches (Abschnitt 5.23)
- ZeroMQ 4.3.5 und Protocol Buffers 3.21.12 (C++)
- Python ab 3.11 mit den Pins aus `model/ns3sionna/requirements_cpuonly.txt`:
  Sionna 2.2.0, Sionna RT 2.2.0, Mitsuba 3.9.1, Dr.Jit 1.5.0 und
  PyTorch 2.9.1+cpu; das vollständige Lock steht in
  `model/ns3sionna/requirements_cpu_ci.lock` (unter anderem NumPy 2.5.2).
  TensorFlow ist keine Laufzeitabhängigkeit.
- Mitsuba-Variante `llvm_ad_mono_polarized` auf CPU, optional
  `cuda_ad_mono_polarized` (Backendvergleich R6)

Die datierten Läufe im Protokoll nennen ihre jeweilige Umgebung; die Läufe bis
Oktober 2026 verwendeten Sionna 2.0.1 und Mitsuba 3.8.0.

Ohne explizite Arraykonfiguration verwendet der Server weiterhin exakt die
bisherige 1x1-Sende- und Empfangsantenne. Die normalisierte SISO-CFR erfüllt

\[
  \frac{1}{N_\mathrm{sc}}\sum_k |h[k]|^2 = 1,
\]

während der Wideband-Pfadverlust separat in dB übertragen wird. Für MIMO gilt
diese Trennung für alle Antennenpaare (Abschnitt 4.3): $H[k]$ enthält
Small-Scale-Fading und der skalare Wideband-Verlust bestimmt die Referenz-SNR.

## 3. Entwicklungsstand

| Phase | Inhalt | Stand |
| --- | --- | --- |
| 0 | Baseline, Versionen, Datenvertrag | abgeschlossen |
| 1 | SU-MIMO-Minimalmodell: MMSE-Kern, MIMO-IPC, HE-Link-Abstraktion, PHY-Einkopplung | abgeschlossen |
| 2 | High-Level-API `SionnaMimoHelper` | abgeschlossen |
| 3 | SU-Precoding: festes $W[k]$, MRT, SVD, Wasserfüllung, quantisiertes Feedback, CSI-Alterung | abgeschlossen |
| 4 | MU-MIMO: Snapshot, festes/ZF/RZF-Precoding, HE-DL-MU-PHY, Laufzeit-CSI, Downlink-Scheduler, UL-Kern und HE-TB-Adapter | im dokumentierten Umfang abgeschlossen; UL ohne Trigger-Scheduler |
| 5 | Kalibrierpilot, Kanal- und Cachestudien, R1–R6 Reproduzierbarkeit und Backends | im dokumentierten Umfang abgeschlossen |
| nach 5 | allgemeine BER-Abbildung (5.20), reziproker HE-Rückkanal (5.21), adaptive MU-Gruppierung und ideale MU-Raten (5.22), HE-Kanäle bis 160 MHz, UDP-Transport | implementiert |
| 6 | MU-MIMO-Realismus und faire SU/MU-Vergleiche | 6.1–6.9 abgeschlossen; 6.10–6.11 geplant, siehe Verbesserungsplan |

Abnahmekriterien und Belege je Unterphase stehen im
[Protokoll](mimo-entwicklung-und-validierung.md).

## 4. Datenmodell und IPC-Vertrag

### 4.1 Tensor und flache Reihenfolge

Für jeden Subcarrier k ist

\[
  \mathbf{H}[k] \in \mathbb{C}^{N_\mathrm{rx}\times N_\mathrm{tx}}.
\]

Der C++-Container und die beiden Protocol-Buffer-Felder csi_real und csi_imag
speichern die Werte flach. Der Index für den Eintrag h[k,r,t] lautet

\[
  i(k,r,t) = (k N_\mathrm{rx} + r)N_\mathrm{tx} + t.
\]

Damit ist k die langsamste und t die schnellste Dimension. Es gelten die
verbindlichen Längen

\[
  |\mathrm{frequencies}| = N_\mathrm{sc},
  \qquad
  |\mathrm{csi\_real}| = |\mathrm{csi\_imag}|
  = N_\mathrm{sc}N_\mathrm{rx}N_\mathrm{tx}.
\]

Die neuen skalaren Felder num_rx_antennas und num_tx_antennas wurden mit den
Feldnummern 9 und 10 an RxNodeInfo angehängt. Der Proto3-Standardwert null wird
beim Empfänger als eins interpretiert. Für eine neue 1x1-Antwort lässt der
Python-Server beide Felder bewusst ungesetzt; ihre serialisierte Darstellung
ist dadurch bytegleich zur alten Nachricht. Alte Sender werden als 1x1 gelesen,
alte Empfänger ignorieren die unbekannten neuen Felder einer MIMO-Antwort.

### 4.2 Transformation aus Sionna

Sionna RT liefert die CFR in der Form

\[
  H_\mathrm{raw}
  [\ell,r,q,t,n,k]
\]

mit Linkindex \(\ell\), RX-Antenne r, TX-Index q, TX-Antenne t, Zeitindex n und
Subcarrier k. Eine ns3sionna-Anfrage enthält genau einen Sender und einen
Zeitpunkt. Deshalb wird ohne squeeze-Operation explizit ausgewählt:

\[
  H_\ell[r,t,k] =
  H_\mathrm{raw}[\ell,r,0,t,0,k].
\]

Vor der Serialisierung wird nach [k,r,t] transponiert und anschließend in
C-Reihenfolge abgeflacht. Dadurch bleiben auch Singleton-Dimensionen sichtbar
und 2x2-Werte landen indexgenau im C++-Container.

### 4.3 Wideband-Verlust und MIMO-Normalisierung

Für die rohe Link-CFR wird die mittlere Leistung gemeinsam über Subcarrier und
Antennenpaare gebildet:

\[
  \bar P =
  \frac{1}{N_\mathrm{sc}N_\mathrm{rx}N_\mathrm{tx}}
  \sum_{k=0}^{N_\mathrm{sc}-1}
  \sum_{r=0}^{N_\mathrm{rx}-1}
  \sum_{t=0}^{N_\mathrm{tx}-1}
  |H_\ell[r,t,k]|^2.
\]

Der übertragene skalare Wideband-Verlust und die normalisierte Matrix lauten

\[
  L_\mathrm{wb} = -10\log_{10}(\bar P)\ \mathrm{dB},
  \qquad
  H_\mathrm{norm}[r,t,k] =
  \frac{H_\ell[r,t,k]}{\sqrt{\bar P}}.
\]

Damit gilt

\[
  \frac{1}{N_\mathrm{sc}N_\mathrm{rx}N_\mathrm{tx}}
  \sum_{k,r,t}|H_\mathrm{norm}[r,t,k]|^2 = 1.
\]

Für $N_\mathrm{rx}=N_\mathrm{tx}=1$ ist dies exakt die bisherige SISO-Normalisierung. Die Aufteilung
der gesamten Sendeleistung auf $N_s$ Streams bleibt davon getrennt und erfolgt
weiterhin im numerischen Modell mit dem Faktor $1/N_s$.

### 4.4 Arraykonfiguration und ns-3-Cache

SimInitMessage besitzt optionale tx_array- und rx_array-Nachrichten mit Zeilen,
Spalten, vertikalem und horizontalem Abstand in Wellenlängen, Elementmuster und
Polarisation. Ohne Nachricht werden exakt die alten Arrays verwendet:
1x1/tr38901/V am Sender und 1x1/dipole/V am Empfänger. SionnaHelper bietet dafür
die kleinen Methoden ConfigureTransmitArray und ConfigureReceiveArray; die
knotenbezogene High-Level-API beschreibt Abschnitt 6.

Die Antwortdimensionen werden aus der tatsächlich von Sionna gelieferten Form
abgeleitet und berücksichtigen damit auch die Polarisation. CacheEntry hält die
CFR nun als MimoChannelMatrix. GetPropagationChannelMatrix erhält die
Dimensionen; GetPropagationCSI bleibt als flache, für 1x1 unveränderte
Kompatibilitätsansicht bestehen.

### 4.5 Mehrnutzer-Snapshot und gerichtete Identität der Unterphase 4.1

Die bestehende gebündelte Antwort bleibt der Transportcontainer. Eine
`ChannelState`-Nachricht bezeichnet genau einen CSI-Zeitpunkt und enthält
weiterhin einen gemeinsamen Sender sowie mehrere `RxNodeInfo`-Nachrichten.
Feld 11 von `RxNodeInfo` ergänzt additiv die Nachricht
`UserChannelIdentity` mit

\[
  I_u=(u, n_{\mathrm{tx}}, n_{\mathrm{rx}}, d, t_{\mathrm{csi}}, A_{\mathrm{rx},u}).
\]

Hier sind $u$ die stabile Nutzer-ID, $n_{\mathrm{tx}}$ und
$n_{\mathrm{rx}}$ die gerichteten Endpunkte, $d$ die explizite Richtung
und $A_{\mathrm{rx},u}$ die vollständige Empfangsarraygeometrie. Der Server
erzeugt ausschließlich `CHANNEL_DIRECTION_DOWNLINK`; Uplink-Snapshots für
Abschnitt 5.17 konstruiert der Aufrufer in ns-3. Fehlt `UserChannelIdentity`, bleibt die vorhandene
SU-/Legacy-Deserialisierung unverändert.

Für einen gültigen Snapshot gelten gleichzeitig

\[
  t_{\mathrm{csi},u}=t_{\mathrm{start}},\qquad
  f_{u,k}=f_k,\qquad
  N_{\mathrm{sc},u}=N_{\mathrm{sc}},\qquad
  N_{\mathrm{tx},u}=N_{\mathrm{tx}}.
\]

Die Empfangsdimension darf dagegen nutzerabhängig sein. Für ein planares
Array mit $R_u$ Zeilen, $C_u$ Spalten und $P_u\in\{1,2\}$
Polarisationsports gilt verbindlich

\[
  N_{\mathrm{rx},u}=R_u C_u P_u.
\]

Jeder Nutzer trägt sein eigenes $A_{\mathrm{rx},u}$; die bisherige globale
RX-Konfiguration wird nicht mehr stillschweigend aus einem anderen Link
abgeleitet. Der aktuelle Server schreibt für jeden von ihm erzeugten
Mehrnutzer-Link die tatsächlich konfigurierte globale Geometrie explizit aus;
Einzelnutzerantworten bleiben identitätsfrei. Der IPC- und
C++-Vertrag kann bereits unterschiedliche Geometrien und
$N_{\mathrm{rx},u}$ innerhalb desselben synthetischen Snapshots abbilden;
eine knotenbezogene High-Level-Konfiguration des Sionna-Raytracings gehört
nicht zu dieser Unterphase.

Die CFR jedes Nutzers verwendet unverändert die Reihenfolge
$i_u(k,r,t)=(kN_{\mathrm{rx},u}+r)N_{\mathrm{tx}}+t$, einen eigenen skalaren
Wideband-Pfadverlust und die Einheitsleistungsnormalisierung

\[
  \frac{1}{N_{\mathrm{sc}}N_{\mathrm{rx},u}N_{\mathrm{tx}}}
  \sum_{k,r,t}|H_u[k,r,t]|^2=1.
\]

`validate_multi_user_snapshot` prüft denselben Vertrag auf der Python-Seite.
`DeserializeMultiUserChannelSnapshot` prüft in C++ zunächst sämtliche Nutzer,
ohne Cachezustand zu verändern, und baut erst danach
`MultiUserChannelSnapshot` auf. Dessen Nutzervektor ist unabhängig von der
Eingabereihenfolge streng aufsteigend nach $u$ sortiert. Gemischte oder
fehlende Identitäten, doppelte Nutzer, falsche Endpunkte/Richtungen,
Zeitstempel, Frequenzraster, TX-Dimensionen, nicht passende RX-Geometrien,
nicht endliche Werte und abweichende Normalisierung werden abgelehnt.

Auch Antworten mit mehreren Look-ahead-Zeitpunkten werden vollständig in
temporäre Einträge dekodiert, bevor der bestehende Cache einen davon
übernimmt. Explizit identifizierte Einträge dürfen nur in ihrer gespeicherten
TX-RX-Richtung getroffen werden. Identitätsfreie alte SU-Einträge behalten
dagegen die bisherige reziproke Schlüsselverwendung. Damit bleibt der
SU-Datenpfad erhalten, während Mehrnutzerzustände weder partiell noch in
umgekehrter Richtung sichtbar werden.

## 5. Numerisches Modell und PHY-Kopplung

### 5.1 Signalmodell

Ohne Precoding gilt je Subcarrier

\[
  \mathbf{y}[k] =
  \sqrt{\frac{P}{N_s}}\,\mathbf{H}[k]\mathbf{x}[k] + \mathbf{n}[k],
\]

mit $N_s=N_\mathrm{tx}$, $E[x x^H]=I$ und räumlich weißem Rauschen
$E[n n^H]=N I$. Die Eingangsgröße

\[
  \rho = \frac{P}{N}
\]

ist die gesamte Referenz-SNR vor der Small-Scale-CFR-Gewichtung. Ohne Precoding
verlangt das Modell $N_\mathrm{rx}\geq N_\mathrm{tx}$. Weniger Streams als
Sendeantennen erfordern ein explizites $W[k]$ (Abschnitt 5.9).

### 5.2 Linearer MMSE-Empfänger

Mit $\alpha=\rho/N_s$ und $G[k]=H[k]^H H[k]$ folgt die
Fehlerkovarianz des linearen MMSE-Detektors:

\[
  \mathbf{E}[k] =
  (\mathbf{I} + \alpha\mathbf{G}[k])^{-1}.
\]

Die Post-Processing-SINR des Streams s ist

\[
  \gamma_s[k] = \frac{1}{E_{s,s}[k]} - 1.
\]

Die Formel berücksichtigt gewünschte Leistung, Inter-Stream-Interferenz und
Rauschverstärkung gemeinsam. Sie ist auch für rangdefiziente H numerisch
definiert, weil I + alpha G positiv definit ist.

### 5.3 SISO-Grenzfall

Für $N_\mathrm{tx}=N_\mathrm{rx}=1$ ergibt sich

\[
  E = \frac{1}{1 + \rho |h|^2},
  \qquad
  \gamma = \rho |h|^2.
\]

Damit ist der neue Kern im skalaren Grenzfall exakt kompatibel mit dem
üblichen SISO-SNR-Modell.

### 5.4 Frequenzkompression

Vor einer MCS-spezifischen Kalibrierung wird je Stream eine
Mutual-Information-erhaltende AWGN-SNR ausgewiesen:

\[
  \gamma_{\mathrm{eff},s} =
  \exp\left(
    \frac{1}{N_\mathrm{sc}}\sum_k \ln(1+\gamma_s[k])
  \right)-1.
\]

Die mittlere ideale spektrale Effizienz über alle Streams ist

\[
  \eta =
  \frac{1}{N_\mathrm{sc}}
  \sum_k\sum_s \log_2(1+\gamma_s[k]).
\]

Diese MI-Größe bleibt eine Validierungsmetrik und ist keine unmittelbare
802.11-Datenrate oder PER. Die HE-PER-Abbildung verwendet stattdessen die
MCS-spezifische EESM-Kompression aus Abschnitt 5.6.

### 5.5 Referenz-SNR aus dem Link Budget

Die skalare Wideband-Dämpfung \(L_\mathrm{wb}\) bleibt von der normalisierten
Small-Scale-CFR getrennt. Aus der gesamten Sendeleistung \(P_\mathrm{tx,dBm}\)
folgen Empfangsleistung und lineare Empfangsleistung

\[
  P_\mathrm{rx,dBm} = P_\mathrm{tx,dBm} - L_\mathrm{wb},
  \qquad
  P_\mathrm{rx} =
  10^{(P_\mathrm{rx,dBm}-30)/10}\ \mathrm{W}.
\]

Mit Rauschbandbreite \(B\) in Hz, Temperatur \(T\) in Kelvin und
Empfängerrauschzahl \(NF\) in dB gelten

\[
  N_\mathrm{th} = kTB,
  \qquad
  F = 10^{NF/10},
  \qquad
  N_\mathrm{rx} = FkTB,
\]

und damit

\[
  \rho =
  \frac{P_\mathrm{rx}}{N_\mathrm{rx}}
  =
  \frac{10^{(P_\mathrm{tx,dBm}-L_\mathrm{wb}-30)/10}}
       {kTB\,10^{NF/10}}.
\]

WifiLinkBudget gibt Empfangsleistung, thermisches Rauschen,
Empfängerrauschen und \(\rho\) separat aus. dB-/Linear- und dBm-/Watt-
Umrechnungen delegieren an DbToRatio, RatioToDb und DbmToW aus
ns-3.40 wifi-utils. Für \(k=1{,}3803\cdot10^{-23}\ \mathrm{J/K}\) wird bewusst
derselbe Zahlenwert wie in ns-3.40 InterferenceHelper verwendet. Das ist die
Provenienz dieser physikalischen Konstante; es ist keine Fit-Konstante.
Anders als InterferenceHelper ist \(T\) hier ein expliziter positiver
Eingabeparameter und nicht fest auf 290 K gesetzt.

\(P_\mathrm{tx}\) ist die Gesamtleistung über alle Spatial Streams; die
Aufteilung durch \(N_s\) erfolgt erst im MMSE-Modell. \(B\) ist die
Empfänger-Rauschbandbreite. Link Budget und MMSE addieren selbst keine externe
Interferenz; der SpectrumWifiPhy-Pfad bewertet sie anschließend skalar gemäß
Abschnitt 5.8. Ein zusätzlicher pauschaler RX-Diversity-Gewinn wird nicht
aufgeschlagen: Array- und Detektorgewinn sind bereits in \(\mathbf H[k]\) und
den Post-MMSE-SINRs enthalten.

### 5.6 Optional gewählte MCS-abhängige EESM-Kompression

Der allgemeine Default steht in Abschnitt 5.20; dieser Abschnitt beschreibt
die explizite Kompatibilitätsoption EESM.

Für HE MCS \(m\) komprimiert EESM alle \(N_\mathrm{sc}N_s\)
Post-MMSE-SINRs mit gleicher Gewichtung:

\[
  \gamma_{\mathrm{EESM},m}
  =
  -\beta_m \ln\left(
    \frac{1}{N_\mathrm{sc}N_s}
    \sum_{k=0}^{N_\mathrm{sc}-1}
    \sum_{s=0}^{N_s-1}
    \exp\left(-\frac{\gamma_s[k]}{\beta_m}\right)
  \right).
\]

\(\beta_m>0\) hat wie \(\gamma\) lineare SINR-Einheiten und ist
MCS-abhängig. SetEesmBeta erwartet den linearen Wert; SetEesmBetaDb ist die
dB-Komfortfunktion. Zur Vermeidung numerischen Unterlaufs wird mit
\(\gamma_{\min}=\min_{k,s}\gamma_s[k]\) äquivalent gerechnet:

\[
  \gamma_{\mathrm{EESM},m}
  =
  \gamma_{\min}
  -\beta_m \ln\left(
    \frac{1}{N_\mathrm{sc}N_s}
    \sum_{k,s}
    \exp\left(-\frac{\gamma_s[k]-\gamma_{\min}}{\beta_m}\right)
  \right).
\]

Für einen flachen Kanal mit identischen SINRs ist das Ergebnis unabhängig von
\(\beta_m\) exakt diese SINR. Das ermöglicht die SISO-AWGN-Paritätsprüfung.

Es werden bewusst keine Default-Betas ausgeliefert. Jeder HE MCS von 0 bis 11
muss bei explizit gewähltem EESM vor der Nutzung konfiguriert werden. Damit enthält der Code keine
unbelegten Kalibrierkonstanten. Die in analytischen Tests verwendeten positiven
Werte sind ausschließlich Formel-Sentinels und ausdrücklich keine
802.11ax-Kalibrierung. Unterphase 5.1 versioniert erstmals einen
Link-Level-Fit für HE MCS 0/BCC/32 Byte/1x1 einschließlich einer getrennten
AWGN-SNR-Korrektur. Andere MCS und PHY-Konfigurationen benötigen eigene
Referenzen. Die bisherige MI-Kompression je
Stream bleibt als modellunabhängige Diagnosemetrik erhalten und wird nicht als
kalibrierte PER-Abbildung ausgegeben.

### 5.7 Abbildung auf ns-3-PER

HeSuMimoLinkAbstraction übernimmt WifiTxVector einschließlich HE-MCS, NSS und
Codeart. NSS muss der Zahl der übertragenen Streams entsprechen. Nach der
ausgewählten effektiven SINR-Abbildung wird
die vorhandene Schnittstelle verwendet:

\[
  \gamma_{\mathrm{model}}=
  \gamma_{\mathrm{EESM},m}10^{\delta_c/10},\qquad
  P_\mathrm{succ} =
  \mathrm{ErrorRateModel::GetChunkSuccessRate}
  (m,\mathrm{TxVector},\gamma_{\mathrm{model}},8L,N_\mathrm{rx}),
  \qquad
  PER = 1-P_\mathrm{succ},
\]

wobei \(L\) die Paketlänge in Byte ist. Im allgemeinen BER-Modus und ohne eine exakt passende
EESM-Phase-5.1-Kalibrierung gilt \(\delta_c=0\). ErrorRateModel ist als ns-3-Attribut
und über SetErrorRateModel konfigurierbar. Standard ist
TableBasedErrorRateModel, also das ns-3.40-Defaultmodell für 802.11n/ac/ax.

Die Kalibrierprovenienz bleibt vollständig bei ns-3: Laut
src/wifi/doc/source/wifi-design.rst stammen die AWGN-PER-Tabellen aus
End-to-End-Linksimulationen mit MATLAB WLAN Toolbox, wurden gegen IEEE-TGn-
Ergebnisse validiert und verwenden die Paketlängenextrapolation aus
IEEE P802.11 TGax 11-14/0803r1. BCC besitzt Referenztabellen für 32 und
1458 Byte mit einer 400-Byte-Schwelle und MCS 0 bis 9; MCS 10/11 fällt auf
YansErrorRateModel zurück. LDPC besitzt eine 1458-Byte-Referenz für MCS 0 bis
11. Die Abstraktion kopiert oder verändert keine dieser Kurven. Die
Phase-5.1-Korrektur verschiebt ausschließlich die ErrorRateModel-Eingabe
für eine exakt passende PHY-Konfiguration. Da sie Erfolgswahrscheinlichkeiten und keine
Zufallsentscheidung ausgibt, ist die Berechnung bei identischen Eingaben
deterministisch.

### 5.8 Einkopplung in SpectrumWifiPhy

Die Integration bleibt auf
SionnaSpectrumPropagationLossModel::DoCalcRxPowerSpectralDensity beschränkt.
Für einen HE-SU-PPDU liest sie \(N_s\) ausschließlich mit
WifiTxVector::GetNss. Vor der Link-Abstraktion müssen
die physikalischen TX-/RX-Antennenzahlen gleich den CFR-Dimensionen, die
maximal unterstützten Spatial Streams mindestens \(N_s\) und
\(N_\mathrm{ant,rx}\geq N_s\) sein. Ohne konfiguriertes Precoding bleibt
zusätzlich unverändert \(N_s=N_\mathrm{tx}\). Mit festem Precoding muss
\(N_s\) dagegen exakt der Spaltenzahl von W[k] entsprechen. Inkonsistenzen
brechen damit vor MMSE, EESM und Paketempfang ab. Der neue kontrollierte Fall
\(N_s<N_\mathrm{tx}\) ist ausschließlich mit explizitem festem W[k] zulässig.

Der SpectrumChannel hat den skalaren Wideband-Pfadverlust bereits auf
params->psd angewendet. Die MIMO-Integration verwendet daher

\[
  P_\mathrm{in} =
  \int S_\mathrm{params}(f)\,\mathrm df \; G_\mathrm{rx}
\]

als bereits pfadverlustbehaftete Empfangsleistung. Der Wideband-Verlust aus
dem Cache wird an dieser Stelle nur noch für den bestehenden Diagnose-Tag
gelesen und nicht erneut multipliziert. Empfangsverstärkung,
Rauschbandbreite, 290 K und Empfängerrauschzahl gehen genau einmal in das
Link Budget ein. Weil ns-3.40 die Rauschzahl nicht lesbar als WifiPhy-Attribut
bereitstellt, verlangt SetReceiverNoiseFigureDb einen expliziten Wert; er muss
mit SpectrumWifiPhy::RxNoiseFigure identisch konfiguriert werden. Ein
fehlender Wert bricht den MIMO-Pfad früh ab.

Detektor und gewählte Effective-SINR-Abbildung (Abschnitte 5.6 und 5.20)
liefern \(\gamma_\mathrm{eff}\). SpectrumWifiPhy erwartet
dagegen weiterhin eine skalare PSD und wendet seine InterferenceHelper-
Berechnung später selbst an. Für das AWGN-Fehlermodell ist dessen interner
Diversity-Faktor

\[
  G_\mathrm{AWGN} =
  \begin{cases}
    N_\mathrm{ant,rx}/N_s, & N_\mathrm{ant,rx}>N_s,\\
    1, & \text{sonst}.
  \end{cases}
\]

Da der MMSE-Schritt den Arraygewinn bereits enthält, wird die äquivalente
skalare Empfangsleistung auf

\[
  P_\mathrm{eq} =
  \frac{\gamma_\mathrm{eff} P_N}{G_\mathrm{AWGN}},
  \qquad P_N = kTB\,10^{NF/10}
\]

gesetzt. InterferenceHelper erhält damit bei zusätzlicher skalarer
Interferenz \(I\)

\[
  \gamma_\mathrm{phy}
  = \frac{P_\mathrm{eq}}{P_N+I}G_\mathrm{AWGN}
  = \gamma_\mathrm{eff}\frac{P_N}{P_N+I}.
\]

Ohne Interferenz gilt exakt
\(\gamma_\mathrm{phy}=\gamma_\mathrm{eff}\); Pfadverlust, thermisches
Rauschen, Rauschzahl und Arraygewinn werden nicht doppelt angewendet.
Zeitvariable Interferenz wirkt weiterhin über SpectrumWifiPhy, jedoch als
skalare Nachbewertung und nicht als subcarrierabhängige
Interferenzkovarianz im MMSE-Detektor.

Der explizite LEGACY_SISO-Modus erhält den früheren skalaren 1x1-Pfad.
Der allgemeine HE-Default verwendet den Payload-Wrapper aus Abschnitt 5.20;
beide benötigen kein EESM-Beta.
Nicht-HE-Kontrollrahmen einer MIMO-PHY verwenden das erste
Antennenpaar, damit Beacon, Association und ACK ohne vorweggenommene
Streamauswahl funktionieren. Der letzte Guard-Bin und das bestehende
CFR-Tag-Format bleiben im 1x1-Fall kompatibel. Für automatisierte Beispiele
kann eine normalisierte feste CFR den Sionna-Cache ersetzen; dieser
deterministische Test-Hook ändert den Produktionspfad nicht. Der MimoRx-Trace
meldet PPDU-UID, Knoten, Effective-SINR, PER und den kleinsten Kanalrang über
alle Subcarrier.

Das Beispiel ns3_wifi_sumimo_minimal.cc erzeugt drei flache, normierte Kanäle
bei HE MCS 5 und 20 dB Referenz-SNR: 1x1 mit \(h=1\), gut konditioniertes 2x2
mit \(\mathrm{diag}(\sqrt{2},\sqrt{2})\) und Rang-1-2x2 mit ausschließlich
Einsen. Zusätzlich führt es den gut konditionierten Kanal mit explizitem
Identitäts-Precoding und mit einem 2x1-Precoder zur Auswahl der ersten
TX-Antenne aus. Es misst realen UDP-Durchsatz über SpectrumWifiPhy und gibt
zusätzlich PER, Stream-SINR, EESM-SINR und Mindestkanalrang aus. Der Aufruf
muss ein positives --eesmBetaLinear liefern. Der im Regressionstest verwendete
Wert 2 ist nur ein expliziter Formel-Sentinel; bei diesen flachen Kanälen ist
das Ergebnis betaunabhängig und stellt keine Produktionskalibrierung dar.

Die deterministische Referenzausgabe lautet:

- 1x1: Rang 1, Stream-/Effective-SINR 20,000 dB, PER 0,000016 und
  68,1408 Mbit/s;
- gut konditioniertes 2x2: Rang 2, beide Stream-SINRs und Effective-SINR
  20,000 dB, PER 0,000016 und 134,3904 Mbit/s;
- Rang-1-2x2: Rang 1, beide Stream-SINRs und Effective-SINR -0,043214 dB,
  PER 1 und 0 Mbit/s;
- Identitäts-Precoding 2x2: dieselben analytischen SINR-, EESM- und
  PER-Ergebnisse wie der offene Vollrangpfad und 133,4784 Mbit/s im
  sequenziellen Netzwerkregressionslauf;
- 2x1-Streamauswahl auf dem 2x2-Kanal: Rang 1, Stream-/Effective-SINR
  23,010300 dB, PER 0 und 68,1504 Mbit/s. Der 3,0103-dB-Unterschied zum
  offenen Einzelstreamvergleich folgt aus der vollen Gesamtleistung für
  \(N_s=1\), nicht aus zusätzlicher Precoderleistung.

### 5.9 Festes Precoding der Unterphase 3.1

MimoPrecodingMatrix ist ein unveränderlicher, dimensionssicherer Werttyp für

\[
  \mathbf W[k]\in\mathbb C^{N_\mathrm{tx}\times N_s},
  \qquad
  1\leq N_s\leq\min(N_\mathrm{tx},N_\mathrm{rx}).
\]

Seine flache Reihenfolge ist verbindlich subcarrier/tx/stream:

\[
  j(k,t,s)=(kN_\mathrm{tx}+t)N_s+s.
\]

Der frequenzselektive Konstruktor erwartet deshalb genau
\(N_\mathrm{sc}N_\mathrm{tx}N_s\) komplexe Koeffizienten. FrequencyFlat
erwartet genau \(N_\mathrm{tx}N_s\) Werte in tx/stream-Reihenfolge und
expandiert sie beim Erzeugen des Werttyps explizit auf alle \(N_\mathrm{sc}\)
Subcarrier. Intern existiert damit kein implizites Broadcasting und jeder
Zugriff besitzt dieselben drei Dimensionen. Alle Real- und Imaginärteile
müssen endlich sein.

Für jeden Subcarrier gilt verpflichtend

\[
  \Vert\mathbf W[k]\Vert_F^2
  =\sum_{t=0}^{N_\mathrm{tx}-1}\sum_{s=0}^{N_s-1}|w_{t,s}[k]|^2
  =N_s.
\]

Die absolute Prüftoleranz beträgt \(10^{-10}\). Eine verletzte Norm wird
abgelehnt und nicht stillschweigend korrigiert. Mit
\(\mathrm E[\mathbf x\mathbf x^H]=\mathbf I\) lautet das erweiterte
Signalmodell

\[
  \mathbf y[k]=
  \sqrt{\frac{P}{N_s}}\,\mathbf H[k]\mathbf W[k]\mathbf x[k]
  +\mathbf n[k].
\]

Damit bleibt \(P\) die gesamte Sendeleistung und

\[
  \mathbf H_\mathrm{eff}[k]=\mathbf H[k]\mathbf W[k]
  \in\mathbb C^{N_\mathrm{rx}\times N_s}.
\]

Der bestehende MMSE-Kern wird ohne neuen Detektortyp auf
\(\mathbf H_\mathrm{eff}\) angewendet. Mit
\(\alpha=\rho/N_s\) gilt weiterhin

\[
  \mathbf E[k]=
  \left(\mathbf I_{N_s}+\alpha
  \mathbf H_\mathrm{eff}^H[k]\mathbf H_\mathrm{eff}[k]\right)^{-1},
  \qquad
  \gamma_s[k]=\frac{1}{E_{s,s}[k]}-1.
\]

SuMimoLinkModel, HeSuMimoLinkAbstraction und der Spectrumadapter besitzen
dafür explizite Precoding-Pfade. Ihre bisherigen Überladungen ohne W[k]
bleiben bestehen und rechnen unverändert direkt mit H[k]. Insbesondere nimmt
der bytegleiche 1x1-IPC-Vertrag kein neues Feld auf: Sionna liefert weiterhin
ausschließlich H[k], W[k] existiert nur in ns-3.

SionnaMimoConfiguration enthält optional precodingMatrix. Validate prüft vor
jeder Helper-Zustandsänderung die TX-Dimension, die Gleichheit von maxNss und
W-Spalten sowie \(N_s\leq N_\mathrm{rx}\). Apply ersetzt den Adapterzustand
entweder durch den vollständig validierten Precoder oder löscht ihn explizit,
sodass erneutes Anwenden einer Phase-2-Konfiguration kein altes W[k]
zurücklässt. Am Laufzeitpfad werden zusätzlich CFR-Subcarrierzahl und beide
CFR-Antennendimensionen geprüft, bevor ErrorRateModel- oder Empfangszustand
verändert wird. WifiTxVector::GetNss muss bei vorhandenem W[k] exakt dessen
Spaltenzahl, andernfalls weiterhin exakt \(N_\mathrm{tx}\) sein.

Unterphase 3.1 implementiert benutzergegebenes festes Precoding, Unterphase
3.2 ergänzt die CFR-abhängige MISO-MRT-Fabrik und Unterphase 3.3 die
deterministische allgemeine SVD-Fabrik mit gleicher oder wassergefüllter
räumlicher Leistung. Alle erzeugen unveränderliche W[k]-Schnappschüsse, die
anschließend denselben H[k]W[k]-Pfad durchlaufen. CSI-Rückmeldung, CSI-Alterung,
automatische Laufzeit-Beamformingmodi und MU-MIMO bleiben außerhalb dieses
Vertrags.

### 5.10 Ein-Stream-MRT/MRC der Unterphase 3.2

Für den eindeutig definierten MISO-Fall \(N_\mathrm{rx}=1\) sei die CFR je
Subcarrier der Zeilenvektor

\[
  \mathbf h[k]\in\mathbb C^{1\times N_\mathrm{tx}}.
\]

Bei \(\Vert\mathbf h[k]\Vert_2>0\) erzeugt
MimoPrecodingMatrix::MaximumRatioTransmission aus perfekter CFR genau einen
Precodervektor

\[
  \mathbf w_\mathrm{MRT}[k]
  =\frac{\mathbf h^H[k]}{\Vert\mathbf h[k]\Vert_2},
  \qquad
  \Vert\mathbf w_\mathrm{MRT}[k]\Vert_2^2=1=N_s.
\]

Damit erfüllt das Ergebnis direkt den Leistungsvertrag aus Abschnitt 5.9 und
der effektive Kanal ist

\[
  \mathbf h[k]\mathbf w_\mathrm{MRT}[k]
  =\Vert\mathbf h[k]\Vert_2.
\]

Der unveränderte Ein-Stream-MMSE-Kern liefert folglich

\[
  E[k]=\frac{1}{1+\rho\Vert\mathbf h[k]\Vert_2^2},
  \qquad
  \gamma[k]=\rho\Vert\mathbf h[k]\Vert_2^2.
\]

Die Normierung erfolgt unabhängig für jeden Subcarrier; das zurückgegebene
W[k] besitzt deshalb dieselbe sc/tx/stream-Reihenfolge wie jeder feste
Precoder. Eine gemeinsame Phasendrehung
\(\mathbf h'[k]=e^{j\phi}\mathbf h[k]\) führt zu
\(\mathbf w'[k]=e^{-j\phi}\mathbf w[k]\) und lässt den effektiven Kanal sowie
die SINR invariant. Besitzt auch nur ein Subcarrier Norm null, wird der gesamte
Erzeugungsaufruf eindeutig mit std::invalid_argument abgelehnt. Es wird weder
eine beliebige Strahlrichtung gewählt noch Energie erzeugt. Nicht endliche
CFR-Koeffizienten werden ebenfalls abgelehnt.

Für \(N_\mathrm{tx}=1\) ist
\(\mathbf H[k]=\mathbf h[k]\in\mathbb C^{N_\mathrm{rx}\times1}\). Dann ist die
Richtung des linearen MMSE-Kombinierers kollinear zu \(\mathbf h[k]\) und die
bestehende Lösung reduziert sich ohne neuen Empfängertyp auf MRC:

\[
  \gamma[k]=\rho\,\mathbf h^H[k]\mathbf h[k]
  =\rho\Vert\mathbf h[k]\Vert_2^2.
\]

Im 1x1-Fall entfernt MRT nur die Kanalphase; der Betrag und damit das
bisherige skalare Ergebnis bleiben exakt erhalten. Für
\(N_\mathrm{tx}>1\) und \(N_\mathrm{rx}>1\) weist die MRT-Funktion den Aufruf
bewusst ab. Eine optimale Ein-Stream-Richtung in diesem allgemeinen Fall ist
der stärkste rechte Singulärvektor und gehört ausschließlich in Unterphase
3.3.

Der ideale numerische Aufruf lautet:

    const auto mrt =
        MimoPrecodingMatrix::MaximumRatioTransmission(channelAtCsiTime);
    const auto result = SuMimoLinkModel::Calculate(channelAtCsiTime, mrt, rho);

Das Ergebnis ist ein unveränderlicher W[k]-Schnappschuss für die übergebene
perfekte CFR. Unterphase 3.2 führt absichtlich keinen automatischen
Helper-/SpectrumWifiPhy-Beamformingmodus, keine CSI-Zeitachse und keine
periodische Aktualisierung ein. Der erzeugte Precoder kann wie jeder feste
2x1-Precoder durch die bereits validierten Pfade aus Unterphase 3.1 geführt
werden; die darauf aufbauende end-to-end Modusauswahl ist nun in Abschnitt
6.7 als Teil der abgeschlossenen Unterphase 3.5 beschrieben.


### 5.11 Deterministisches SVD-Precoding und Leistungsallokation der Unterphase 3.3

Für jeden Subcarrier berechnet
MimoPrecodingMatrix::SingularValueDecomposition aus der explizit übergebenen
perfekten CFR eine dünne Jacobi-SVD

\[
  \mathbf H[k]=\mathbf U[k]\boldsymbol\Sigma[k]\mathbf V^H[k],
  \qquad
  \sigma_0[k]\geq\sigma_1[k]\geq\ldots\geq0.
\]

Die Streamzahl wird nicht aus dem Kanal erraten, sondern als \(N_s\) explizit
übergeben und muss

\[
  1\leq N_s\leq\min(N_\mathrm{tx},N_\mathrm{rx})
\]

erfüllen. Der numerische Rang je Subcarrier ist

\[
  r[k]=\#\left\{i:\sigma_i[k]>
  \tau_\mathrm{rank}\sigma_0[k]\right\}.
\]

Der dokumentierte Standard ist
\(\tau_\mathrm{rank}=10^{-12}\); ein benutzergegebener Wert muss endlich
und strikt in (0,1) liegen. Gilt auf auch nur einem Subcarrier
\(r[k]<N_s\), wird der gesamte Fabrikaufruf mit Subcarrierindex, geforderter
Streamzahl und gefundenem Rang abgelehnt. Es gibt weder eine versteckte
Regularisierung noch eine stille Verringerung von \(N_s\). Nicht endliche
CFR-Koeffizienten werden vor der Zerlegung zurückgewiesen.

Die von Eigen absteigend gelieferten Singularwerte erhalten zusätzlich eine
explizite deterministische Vektorkonvention. Zwei Werte derselben Zerlegung
gelten bei

\[
  |\sigma_i-\sigma_j|\leq10^{-12}\sigma_0
\]

als numerisch gleich. Für jede solche entartete Gruppe wird nicht die vom
SVD-Algorithmus beliebig gewählte Basis übernommen. Stattdessen bildet ns-3
den eindeutigen Unterraumprojektor
\(\mathbf P=\mathbf V_g\mathbf V_g^H\), projiziert die kanonischen
TX-Koordinatenachsen und orthonormalisiert sie deterministisch. Je Schritt
wird die Achse mit der größten Residualnorm gewählt; numerisch gleiche
Kandidaten verwenden den kleinsten TX-Index. Abschließend wird jeder
Singulärvektor so phasengedreht, dass sein betragsgrößter Eintrag reell und
nicht negativ ist; bei gleichem Betrag gewinnt ebenfalls der kleinste
TX-Index. Damit sind Reihenfolge, Vorzeichen beziehungsweise komplexe Phase
und die Basis bei gleichen Singularwerten vollständig festgelegt.

#### Gleiche Leistung als Standard

Im Standardmodus MimoPowerAllocationMode::EQUAL_POWER gilt für alle gewählten
Moden

\[
  f_s[k]=\frac{1}{N_s},
  \qquad
  \mathbf W[k]=[\mathbf v_0[k],\ldots,\mathbf v_{N_s-1}[k]].
\]

Damit besitzt jede Spalte Norm eins und der Vertrag aus Abschnitt 5.9 bleibt
unverändert:

\[
  \Vert\mathbf W[k]\Vert_F^2=N_s.
\]

Die SVD-Moden sind orthogonal. Der unveränderte MMSE-Kern liefert deshalb
ohne Inter-Stream-Interferenz

\[
  \gamma_s[k]=\frac{\rho}{N_s}\sigma_s^2[k].
\]

Der 1x1-Grenzfall verwendet den einzigen rechten Singulärvektor mit
Einheitsnorm und reproduziert das bisherige skalare Ergebnis exakt. Die
Optionen verwenden für die normierten Leistungsdiagnosen standardmäßig
\(\rho=1\) und \(N=1\); die gleichmäßige Richtungsauswahl ist davon
unabhängig.

#### Optionale räumliche Wasserfüllung

Wasserfüllung wird nur durch die explizite Auswahl
MimoPowerAllocationMode::WATER_FILLING aktiviert. Sie verteilt die Leistung
ausschließlich über die \(N_s\) bereits gewählten räumlichen SVD-Moden eines
Subcarriers. Zwischen Subcarriern wird keine Leistung verschoben; spektrale
Maske und Gesamtleistung je Subcarrier bleiben daher unverändert. Mit
Rauschleistung \(N>0\), Referenz-SNR \(\rho>0\), Gesamtleistung
\(P=\rho N\) und Modengewinn \(g_s[k]=\sigma_s^2[k]\) lauten die
Leistungsanteile

\[
  f_s[k]=\left(
    \nu[k]-\frac{1}{\rho g_s[k]}
  \right)^+,
  \qquad
  \sum_{s=0}^{N_s-1}f_s[k]=1.
\]

Der aktive Modensatz und der normierte Wasserstand \(\nu[k]\) werden
deterministisch aus den absteigend sortierten Moden bestimmt. Eine Mode am
exakten Aktivierungsschwellwert bleibt inaktiv. Der Precoder skaliert danach

\[
  \mathbf w_s[k]=\sqrt{N_s f_s[k]}\,\mathbf v_s[k].
\]

Somit gilt auch bei inaktiven Nullspalten exakt

\[
  \sum_s\Vert\mathbf w_s[k]\Vert_2^2
  =N_s\sum_s f_s[k]=N_s.
\]

Die physikalisch ausgewiesene Modenleistung und der Wasserstand sind

\[
  p_s[k]=P f_s[k],
  \qquad
  \mu[k]=P\nu[k].
\]

Für jede aktive Mode erfüllen sie die KKT-Bedingung

\[
  p_s[k]+\frac{N}{g_s[k]}=\mu[k],
\]

während inaktive Moden keinen negativen Leistungsanteil erhalten. Eine
abschließende Rundungskorrektur wird ausschließlich auf den letzten aktiven
Anteil angewendet, sodass die Anteile wieder exakt zur normierten
Gesamtleistung summieren. Alle Gewinne, Anteile und Wasserstände werden auf
Endlichkeit und Nichtnegativität geprüft.

MimoSvdPrecodingResult hält den festen Precoder sowie pro Subcarrier
numerischen Rang, gewählte Singularwerte, aktive Modenzahl, Leistungsanteile,
absolute Modenleistungen, deren Summe und den Wasserstand. Zusätzlich werden
Rauschleistung, Referenz-SNR, Gesamtleistung und Rangtoleranz unverändert
ausgewiesen. Ein idealer Aufruf mit Wasserfüllung lautet:

    MimoSvdPrecodingOptions options;
    options.powerAllocation = MimoPowerAllocationMode::WATER_FILLING;
    options.referenceSnrLinear = rho;
    options.noisePower = noisePower;

    const auto svd = MimoPrecodingMatrix::SingularValueDecomposition(
        channelAtCsiTime, numStreams, options);
    const auto result = SuMimoLinkModel::Calculate(
        channelAtCsiTime, svd.GetPrecodingMatrix(), options.referenceSnrLinear);

Wie MRT erzeugt auch SVD ausschließlich einen unveränderlichen perfekten-CSI-
W[k]-Schnappschuss. Unterphase 3.3 aktiviert weder SU_BEAMFORMING im Helper
noch automatische Aktualisierung, Feedback, CSI-Zeitbezug oder einen neuen
SpectrumWifiPhy-Pfad. Der vorhandene feste-W[k]-Vertrag ist die einzige
Integration; Unterphase 3.5 verwendet genau diesen Vertrag nun für die
benutzerseitige end-to-end Modusauswahl, ohne die SVD- oder
Leistungsallokationssemantik zu verändern.

### 5.12 Quantisierte HE-/EHT-SU-Rückmeldung und CSI-Alterung der Unterphase 3.4

#### Unterstützter Feedbackumfang und Abgrenzung

MimoCompressedBeamformingFeedback bildet die semantische komprimierte
Beamformingmatrix \(\mathbf V[k]\) aus der HE-/EHT-SU-Rückmeldung ab. IEEE
802.11ax beschreibt diese Matrix als geordnete Folge von
\(\phi\)-Phasenwinkeln und reellen \(\psi\)-Givens-Winkeln. EHT übernimmt
dieselbe komprimierte Darstellung mit erweiterten Grenzen für \(N_c\) und
\(N_r\); dies ist auch in der öffentlichen
[IEEE-802.11be-Beamforming-Korrespondenz](https://www.ieee802.org/11/email/stds-802-11-tgbe/msg01987.html)
festgehalten. Die öffentlich gelisteten
[HE-Comment-Resolution-Dokumente](https://www.ieee802.org/11/Reports/tgax_update.htm)
verweisen auf die HE Compressed Beamforming Report- und
SU-MIMO-Beamforming-Klauseln. Die Implementierung unterstützt daraus bewusst
folgenden schmalen Vertrag:

- ausschließlich Single-User-Feedback für eine semi-unitäre
  Gleichleistungs-SVD-Matrix mit \(1\leq N_s\leq N_\mathrm{tx}\);
- HE mit höchstens acht und EHT mit höchstens 16 TX-Antennen;
- das grobe SU-Codebook mit \(b_\phi=4,\ b_\psi=2\) sowie das feine
  SU-Codebook mit \(b_\phi=6,\ b_\psi=4\); seit Unterphase 6.6 zusätzlich
  die HE-MU-Codebooks \((7,5)\) und \((9,7)\);
- eine Matrix je modelliertem Subcarrier und einen unquantisierten
  Forschungsgrenzfall.

Der Typ ist absichtlich kein serialisierter IEEE-802.11-Action-Frame.
MIMO-Control-, Average-SNR-/CQI-Felder, MAC-Header, Segmentierung,
Interpolation und RU-/Partial-Bandwidth-Auswahl sind nicht implementiert.
Tongruppierung \(N_g\), MU-Codebooks und das Delta-SNR der MU-Rückmeldung
nutzt nur die MU-Kanalschätzung aus Abschnitt 5.25.
Wassergefülltes W[k] wird ebenfalls nicht als \(\mathbf V[k]\) ausgegeben,
weil dessen Spalten nicht semi-unitär sind; die Richtungsrückmeldung und eine
separate Leistungsallokation werden nicht fälschlich vermischt.

#### Givens-Darstellung und verbindliche Winkelreihenfolge

Sei \(m=\min(N_s,N_\mathrm{tx}-1)\). Für jede Stufe
\(i=0,\ldots,m-1\) enthält \(\mathbf D_i\) auf den Diagonaleinträgen
\(i,\ldots,N_\mathrm{tx}-2\) die Phasen
\(\exp(j\phi_{r,i})\); der letzte Eintrag und die Einträge vor \(i\) sind
eins. \(\mathbf G_{l,i}^{T}(\psi_{l,i})\) ist die reelle Rotation, deren
\((i,l)\)-Block

\[
  \begin{bmatrix}
    \cos\psi_{l,i} & -\sin\psi_{l,i}\\
    \sin\psi_{l,i} &  \cos\psi_{l,i}
  \end{bmatrix}
\]

lautet. Die Rekonstruktion verwendet exakt

\[
  \widehat{\mathbf V}[k]
  =
  \left[
  \prod_{i=0}^{m-1}
    \mathbf D_i
    \left(
      \mathbf G_{i+1,i}^{T}
      \cdots
      \mathbf G_{N_\mathrm{tx}-1,i}^{T}
    \right)
  \right]
  \mathbf I_{N_\mathrm{tx}\times N_s},
\]

also die Reihenfolge aus IEEE 802.11, Gl. 19-79: $\mathbf G_{N_\mathrm{tx}-1,i}^T$
wirkt zuerst. Encode dreht dazu die unteren Zeilen von oben nach unten in Zeile
$i$: mit $t_i=|v_{i,i}|$ gilt
$\psi_{l,i}=\operatorname{atan2}(|v_{l,i}|,t_{l-1})$ und
$t_l=\sqrt{t_{l-1}^2+|v_{l,i}|^2}$. Bis Unterphase 6.6 stand das Produkt in
umgekehrter Reihenfolge; Kodierung und Rekonstruktion waren untereinander
konsistent, die Winkel für $N_\mathrm{tx}\geq3$ aber nicht die des Standards.
Für $N_\mathrm{tx}\leq2$ ändert die Korrektur nichts (Protokoll 7.27). Die
Gleichung ist hier aus der Erinnerung an den Standardtext wiedergegeben und
noch nicht gegen das Dokument geprüft.

Die flache Reihenfolge je Subcarrier ist für jede Stufe zuerst

\[
  \phi_{i,i},\ldots,\phi_{N_\mathrm{tx}-2,i}
\]

und danach

\[
  \psi_{i+1,i},\ldots,\psi_{N_\mathrm{tx}-1,i}.
\]

Die getrennten ganzzahligen \(\phi\)- und \(\psi\)-Arrays sind innerhalb
ihres Typs subcarrier-major. Die Zahl der Winkel jedes Typs lautet

\[
  A =
  \sum_{i=0}^{m-1}(N_\mathrm{tx}-i-1).
\]

Encode entfernt die für die Linkmetrik irrelevante Phase jeder SVD-Spalte
deterministisch, extrahiert danach die idealen Winkel stufenweise und
quantisiert nur diese Winkel. FromQuantizedAngles überspringt die Extraktion
und erzeugt aus bekannten Integerindizes eine bitgenaue Referenzdarstellung.
Reconstruct ist davon getrennt und verwendet ausschließlich die gespeicherten
Indizes. Die idealen SVD-, Feedback- und Rekonstruktionsobjekte bleiben damit
einzeln prüfbar.

#### Deterministische Quantisierung und Grenzwerte

Für \(\phi\in[0,2\pi)\) und \(2^{b_\phi}\) Zellen gelten

\[
  q_\phi =
  \left\lfloor
    \frac{2^{b_\phi}\phi}{2\pi}
  \right\rfloor,
  \qquad
  \widehat\phi =
  \frac{2\pi(q_\phi+\tfrac12)}{2^{b_\phi}}.
\]

Vor der Quantisierung wird \(\phi\) modulo \(2\pi\) normalisiert; der obere
Rand \(2\pi\) fällt damit eindeutig auf Index null. Für
\(\psi\in[0,\pi/2]\) gilt

\[
  q_\psi =
  \min\left(
    2^{b_\psi}-1,
    \left\lfloor
      \frac{2^{b_\psi+1}\psi}{\pi}
    \right\rfloor
  \right),
  \qquad
  \widehat\psi =
  \frac{\pi(q_\psi+\tfrac12)}{2^{b_\psi+1}}.
\]

Damit rekonstruieren auch die minimalen und maximalen Indizes stets die
Zellmitte und nie einen mehrdeutigen periodischen Rand. Nicht passende
Indexanzahlen und Werte außerhalb der gewählten Bitbreite werden vor der
Rekonstruktion mit std::invalid_argument abgelehnt. Der unquantisierte Modus
speichert das bereits validierte feste W[k] direkt, rekonstruiert es
koeffizientenexakt und weist null Feedbackbits aus; null bedeutet hier
„kein endlicher Drahtumfang modelliert“ und nicht ein kostenloses
Standardfeedback.

Der reine Winkelumfang ohne PHY-/MAC-Header und ohne CQI ist

\[
  B_\mathrm{fb}
  =
  N_\mathrm{sc} A (b_\phi+b_\psi).
\]

Für eine 2x1-Matrix sind dies je Subcarrier sechs Bit im groben und zehn Bit
im feinen SU-Codebook. Eine 3x2-Matrix besitzt je Typ drei Winkel und benötigt
im feinen Profil 30 Bit je Subcarrier.

#### Leistungsrenormierung und Diagnosegrößen

Obwohl das Produkt idealer Rotationen semi-unitär ist, wird jede quantisiert
rekonstruierte Matrix vor dem bestehenden festen-W[k]-Konstruktor explizit
erneut normalisiert. Mit

\[
  P_\mathrm{vor}[k]
  =
  \Vert\widehat{\mathbf V}[k]\Vert_F^2,
  \qquad
  a[k]=\sqrt{\frac{N_s}{P_\mathrm{vor}[k]}},
  \qquad
  \mathbf W_q[k]=a[k]\widehat{\mathbf V}[k]
\]

gilt anschließend wieder

\[
  \Vert\mathbf W_q[k]\Vert_F^2=N_s.
\]

MimoFeedbackReconstruction weist \(P_\mathrm{vor}[k]\), \(a[k]\) und die
endgültige Leistung getrennt aus. Nullleistung, nicht endliche Werte oder ein
Ergebnis außerhalb des festen-W[k]-Vertrags werden abgelehnt.

MimoFeedbackDiagnostics meldet neben \(B_\mathrm{fb}\) zwei
phaseninvariante Fehler je Subcarrier. Für normierte ideale und
rekonstruierte Spalten sind dies der mittlere Spalten-Chordalfehler

\[
  e_\mathrm{ch}[k]
  =
  \sqrt{
    \frac1{N_s}\sum_s
    \left(
      1-
      \frac{
        |\mathbf w_s^H[k]\mathbf w_{q,s}[k]|^2
      }{
        \Vert\mathbf w_s[k]\Vert_2^2
        \Vert\mathbf w_{q,s}[k]\Vert_2^2
      }
    \right)
  }
\]

und der RMS-Koeffizientenfehler nach optimaler gemeinsamer Phasenausrichtung
jeder Spalte. Zusätzlich stehen die Mittelwerte über alle Subcarrier bereit.
Damit kann der Fehler ohne willkürliche SVD-Spaltenphase verglichen werden.
Auf den Referenzvektoren ist das feine Codebook nicht schlechter als das
grobe.

#### Explizite CSI-Zeitachse

MimoCsiAgingModel::Select erhält ausschließlich die zur Auswahl verwendete
Schätzung

\[
  \widehat{\mathbf H}[k,t_\mathrm{csi}]
\]

sowie \(t_\mathrm{csi}\), \(t_\mathrm{tx}\) und eine
MimoCsiSelectionConfiguration. Mit Aktualisierungsintervall \(T_u\geq0\) und
Feedbackverzögerung \(d_\mathrm{fb}\geq0\) ist der neueste zum Sendezeitpunkt
verfügbare Schätzzeitpunkt verbindlich

\[
  t_\mathrm{csi}
  =
  \begin{cases}
    t_\mathrm{tx}-d_\mathrm{fb}, & T_u=0,\\
    T_u\left\lfloor
      \dfrac{t_\mathrm{tx}-d_\mathrm{fb}}{T_u}
    \right\rfloor, & T_u>0.
  \end{cases}
\]

Ein Sendezeitpunkt vor \(d_\mathrm{fb}\) besitzt noch kein verfügbares
Feedback. Ein explizit übergebener Zeitstempel, der nicht der Gleichung
entspricht, wird abgelehnt. Das ausgewiesene CSI-Alter ist

\[
  \Delta t_\mathrm{CSI}=t_\mathrm{tx}-t_\mathrm{csi}.
\]

\(T_u=0\) und \(d_\mathrm{fb}=0\) bilden den perfekten Nullalter-Grenzfall.
Select berechnet aus \(\widehat{\mathbf H}[k,t_\mathrm{csi}]\) zuerst das
deterministische Gleichleistungs-SVD-W[k], danach Feedback und Rekonstruktion.
CalculateLink verlangt dagegen die davon getrennt übergebene aktuelle CFR

\[
  \mathbf H[k,t_\mathrm{tx}]
\]

und berechnet ausschließlich
\(\mathbf H[k,t_\mathrm{tx}]\mathbf W_q[k]\). Der CSI-Schnappschuss wird in
diesem Schritt nicht gespeichert oder wiederverwendet. Derselbe feste
Precoder kann an HeSuMimoLinkAbstraction übergeben werden; dadurch verwenden
auch EESM und PER explizit die aktuelle CFR. Eine kontrollierte orthogonale
Subraumrotation liefert im Test mit altem W null SINR und eine entsprechend
schlechtere PER, während ein statischer Kanal trotz positiven Alters
unverändert bleibt.

MimoCsiStateIdentity ist der vollständige wertbasierte Schlüssel des
Auswahlzustands. Er enthält gerichtete TX- und RX-Node-IDs, beide
Arraygeometrien einschließlich Abstand, Muster, Polarisation und Orientierung,
den Precodingmodus, HE-/EHT-Feedbackprofil und \(t_\mathrm{csi}\).
Vertauschte Richtung, eine geänderte Arraykonfiguration, ein anderes Profil
oder ein anderer CSI-Zeitstempel sind damit verschiedene Zustände. Diese
Identität ist von der bestehenden rohen Sionna-PropagationCache-Ablage
getrennt und verhindert, dass ein späterer Laufzeitcache versehentlich
Precoderzustände verschiedener Richtungen oder Konfigurationen teilt.

Der ideale Aufruf ohne Quantisierung lautet:

    MimoCsiSelectionConfiguration configuration;
    configuration.numStreams = numStreams;
    configuration.feedback.codebook =
        MimoFeedbackCodebook::UNQUANTIZED;
    configuration.timing.updateInterval = MilliSeconds(5);
    configuration.timing.feedbackDelay = MilliSeconds(2);

    const auto selection = MimoCsiAgingModel::Select(
        channelEstimateAtCsiTime,
        csiTimestamp,
        transmissionTimestamp,
        configuration);
    const auto currentLink = selection.CalculateLink(
        channelAtTransmissionTime,
        referenceSnrLinear);

Der Vertrag bleibt bewusst keine automatische Simulationstaktung. Unterphase
3.5 bindet ihn nun durch einen expliziten SelectPrecoding-Aufruf an
SionnaMimoHelper und SpectrumWifiPhy: Der Anwender übergibt CSI- und
Sendezeitpunkt, der Helper hält das unveränderliche Ergebnis und Apply nutzt
anschließend den vorhandenen festen-W[k]-Pfad. Periodische Ereignisse oder
MAC-Feedbackframes werden dadurch nicht vorgetäuscht.


### 5.13 Festes Downlink-MU-Precoding und Interferenzmodell der Unterphase 4.2

`DlMuMimoPrecodingMatrix` bettet den unveränderten,
leistungsvalidierten `MimoPrecodingMatrix`-Tensor ein. Der Index eines
Eintrags im Zuordnungsvektor ist die globale Precoder-Spalte $c$; der Eintrag

\[
  a_c=(u,s_u)
\]

nennt die stabile Nutzer-ID $u$ und den nutzerlokalen Stream $s_u$. Die lokalen
Streamindizes jedes Nutzers beginnen bei null und sind lückenlos. Jeder Nutzer
des Phase-4.1-Snapshots erhält mindestens einen Stream, und kein Stream darf
auf einen nicht vorhandenen Nutzer zeigen.

Die Phase-3-Normierung gilt jetzt über alle gleichzeitig gesendeten Spalten:

\[
  \Vert W[k]\Vert_F^2=N_{s,\mathrm{ges}}.
\]

Mit der expliziten Spaltenleistung

\[
  q_c[k]=\sum_t |W_{t,c}[k]|^2,\qquad
  \sum_c q_c[k]=N_{s,\mathrm{ges}}
\]

beträgt der Anteil der gesamten AP-Leistung für Spalte $c$ genau
$q_c[k]/N_{s,\mathrm{ges}}$. Gleiche Spaltennormen ergeben gleiche Leistung;
abweichende Nutzer- oder Streamgewichte stehen sichtbar in $W[k]$, ohne die
Gesamtleistung zu ändern.

Für Nutzer $u$ wird zunächst der vollständige effektive Kanal gebildet:

\[
  G_u[k]=H_u[k]W[k]
    =\left[g_{u,0}[k],\ldots,g_{u,N_{s,\mathrm{ges}}-1}[k]\right].
\]

Die nutzerspezifische Referenz-SNR $\rho_u$ enthält den getrennten
Wideband-Pfadverlust und die Empfängerrauschleistung. Für jede globale Spalte
gilt derselbe Symbolleistungsfaktor

\[
  \alpha_u=\frac{\rho_u}{N_{s,\mathrm{ges}}}.
\]

Der lineare Empfänger verwendet die vollständige Kovarianz aller gewünschten
und fremden Spalten,

\[
  R_u[k]=I+\alpha_u G_u[k]G_u^H[k],
  \qquad
  f_{u,c}[k]=R_u^{-1}[k]g_{u,c}[k].
\]

Die Skalierung von $f_{u,c}$ ist für die SINR ohne Bedeutung. Der ausgegebene
gewünschte Anteil und die Inter-User-Interferenz nach Kombination lauten

\[
  D_{u,c}[k]=\alpha_u|f_{u,c}^H[k]g_{u,c}[k]|^2,
\]

\[
  I_{u,c}^{\mathrm{MU}}[k]
    =\alpha_u\sum_{d:a_d=(v,\cdot),\,v\ne u}
      |f_{u,c}^H[k]g_{u,d}[k]|^2.
\]

Mit dem analogen Intra-User-Anteil über die anderen Streams desselben Nutzers
und $N_{u,c}[k]=\Vert f_{u,c}[k]\Vert_2^2$ folgt

\[
  \gamma_{u,c}[k]
    =\frac{D_{u,c}[k]}
      {N_{u,c}[k]+I_{u,c}^{\mathrm{intra}}[k]
       +I_{u,c}^{\mathrm{MU}}[k]}.
\]

Für genau einen Nutzer ist dies algebraisch derselbe lineare MMSE-Vertrag wie
in Phase 3. Das gilt auch für den 1x1-Grenzfall und für null SNR
beziehungsweise einen verschwindenden effektiven Kanal.

`HeDlMuMimoLinkAbstraction` komprimiert anschließend ausschließlich die
SINR-Werte des jeweiligen Nutzers. Im expliziten EESM-Modus lautet die
Kompression wie folgt; im Default ersetzt die BER-Abbildung aus Abschnitt 5.20
diese Form bei gleicher nutzerweiser Trennung:

\[
  \gamma_{\mathrm{eff},u}
   =-\beta_{m_u}\ln\left(
      \frac{1}{N_{\mathrm{sc}}N_{s,u}}
      \sum_{k,s_u}\exp\left(-\frac{\gamma_{u,s_u}[k]}{\beta_{m_u}}\right)
    \right).
\]

MCS $m_u$, EESM-$\beta_{m_u}$, `WifiTxVector` und Paketgröße gehören
explizit zum Nutzer. Die anschließende ErrorRateModel-Abfrage ist daher
getrennt und kann für zwei Nutzer unterschiedliche PER liefern.

Vor der Berechnung werden Snapshotrichtung und -ordnung, CSI-Zeitidentität,
Frequenzraster, CFR-/Precoderdimensionen, endliche Koeffizienten, die
vollständige Spaltenzuordnung, nutzerweise Stream-/RX-Grenzen sowie genau eine
SNR- und HE-Eingabe je Nutzer geprüft. Konstruktion und Berechnung sind
wertbasiert; eine Ablehnung verändert weder Snapshot noch Precoder oder
EESM-Konfiguration. Der Kern konsumiert den Phase-4.1-Snapshot nur lesend und
ändert weder Protocol Buffers, Batching noch Cache.

### 5.14 Ideales Downlink-ZF und regularisiertes ZF der Unterphase 4.3

Die wertbasierten Fabriken `DlMuMimoPrecodingMatrix::ZeroForcing` und
`RegularizedZeroForcing` konsumieren denselben vollständig validierten
Phase-4.1-Snapshot wie der feste Phase-4.2-Kern. Der absichtlich schmale
Vertrag umfasst gleichzeitige perfekte Downlink-CSI, genau eine
Empfangsantenne und genau den lokalen Stream null je Nutzer. Für $U$ Nutzer
und $N_\mathrm{tx}$ AP-Antennen gilt $1\leq U\leq N_\mathrm{tx}$.
Seit Unterphase 6.9 erhält ein Nutzer mit $N_r$ Antennen genau einen Stream je
Antenne (Abschnitt 5.27); mit $N_r=1$ gilt der hier beschriebene Fall
unverändert.

Die Nutzer des Snapshots liegen bereits streng aufsteigend nach stabiler
Nutzer-ID vor. Die als Menge behandelten Streamanforderungen dürfen in
beliebiger Reihenfolge eingegeben werden, müssen aber exakt $(u,0)$ einmal
für jeden Snapshotnutzer enthalten. Die ausgegebenen Spalten und
`DlMuMimoStreamMapping`-Einträge folgen immer der stabilen Snapshotreihenfolge.
Pro Subcarrier entsteht damit eindeutig

\[
  \bar H[k]=\begin{bmatrix}H_{u_0}[k]\\ \vdots\\ H_{u_{U-1}}[k]\end{bmatrix}
  \in\mathbb C^{U\times N_\mathrm{tx}}.
\]

ns-3 berechnet eine dünne Jacobi-SVD

\[
  \bar H[k]=U_H[k]\Sigma[k]V_H^H[k],
  \qquad \sigma_0[k]\geq\ldots\geq\sigma_{U-1}[k]\geq0.
\]

Wie in Phase 3 ist die dokumentierte Standardrangschwelle
$\tau_\mathrm{rank}=10^{-12}$; ein expliziter Wert muss endlich und strikt
in $(0,1)$ liegen. Der numerische Rang zählt genau die Werte
$\sigma_i[k]>\tau_\mathrm{rank}\sigma_0[k]$. Auf jedem Subcarrier muss er
$U$ betragen. Es gibt weder abgeschnittene schwache Nutzermoden noch eine
stille Nutzerreduktion oder versteckte Regularisierung.

Für ZF wird auf dem vollständig akzeptierten Zeilenraum die ungekürzte
Moore-Penrose-Pseudoinverse verwendet:

\[
  \widetilde W_\mathrm{ZF}[k]
    =V_H[k]\,\mathrm{diag}(\sigma_i^{-1}[k])\,U_H^H[k].
\]

RZF besitzt keinen Defaultparameter. Der Aufrufer muss ein endliches, strikt
positives dimensionsloses $\alpha$ angeben; für die gemeinsam normierte CFR
gilt

\[
  \widetilde W_\mathrm{RZF}[k]
    =V_H[k]\,\mathrm{diag}\!\left(
      \frac{\sigma_i[k]}{\sigma_i^2[k]+\alpha}\right)U_H^H[k]
    =\bar H^H[k]\left(\bar H[k]\bar H^H[k]+\alpha I\right)^{-1}.
\]

Singulärwerte und zugehörige linke/rechte Vektoren bleiben als gekoppelte,
absteigend gelieferte Tripel zusammen. Die vollständige Pseudoinversen-
beziehungsweise Filtermatrix ist bei exakt gleichen Singularwerten invariant
gegen Basisrotationen und gemeinsame Spaltenphasen; nahezu gleiche, aber
verschiedene Werte behalten ihren eigenen Filterfaktor. Da keine einzelnen
Moden als Nutzerstrahlen exportiert werden, gelangt keine beliebige
SVD-Basiswahl in die Nutzerordnung. Wiederholte Auswahl und umgekehrte
Anforderungsreihenfolge liefern im nativen Test koeffizientengleiche
Ergebnisse.

Erst nach vollständiger Auswahl wird pro Subcarrier ein einziger reeller
Skalierungsfaktor angewendet:

\[
  W[k]=\sqrt{\frac{U}{\Vert\widetilde W[k]\Vert_F^2}}\,
       \widetilde W[k],
  \qquad \Vert W[k]\Vert_F^2=U.
\]

Damit bleibt $P$ exakt die gesamte AP-Sendeleistung aus Unterphase 4.2. Die
globale Skalierung erhält die ZF-Nullstellen. RZF bleibt auf vollrangigen,
schlecht konditionierten Kanälen endlich; auch RZF akzeptiert absichtlich
keinen numerischen Rangverlust, weil Regularisierung in Unterphase 4.3 keine
nicht planbare Nutzergruppe kaschiert.

Vor SVD oder Ergebniskonstruktion werden Richtung, Zeit, Nutzerordnung,
Frequenzraster, Dimensionen, Endlichkeit, Last, Streamanforderungen,
RX-Antennenzahl, Rangtoleranz und gegebenenfalls $\alpha$ geprüft. Jede
Ablehnung ist `std::invalid_argument` und verändert keinen Zustand. Das
fertige Objekt läuft unverändert durch `DlMuMimoLinkModel` sowie die
bestehenden nutzerweisen MMSE-, EESM- und PER-Pfade. Protocol Buffers,
Serialisierung, Batching, Cache, ZMQ, Sionna RT und SpectrumWifiPhy werden
durch Unterphase 4.3 nicht geändert.

**SNR-gewichtetes MMSE (Unterphase 6.8).** RZF arbeitet auf der normierten
CFR mit freiem $\alpha$ und ignoriert damit ungleiche Pfadverluste.
`DlMuMimoPrecodingMatrix::Mmse` gewichtet jede Nutzerzeile mit der
Referenz-SNR $\rho_u$ (`DlMuMimoUserSnr::referenceSnrLinear`, dieselbe Größe
wie in `DlMuMimoLinkModel`):

\[
  \widetilde W_\mathrm{MMSE}[k]
    =\bar H_\rho^H[k]\left(\bar H_\rho[k]\bar H_\rho^H[k]+U I\right)^{-1},
  \qquad \bar H_\rho[k]=\mathrm{diag}\bigl(\sqrt{\rho_u}\bigr)\bar H[k].
\]

Das ist RZF auf $\bar H_\rho$ mit $\alpha=U$ (bei Mehrantennen-Stationen
$\alpha=S$, Abschnitt 5.27); SVD, Rangprüfung (auf
$\bar H_\rho$, positive Zeilengewichte ändern den Rang nicht), Ablehnungen und
die Normierung $\Vert W[k]\Vert_F^2=U$ sind die von ZF/RZF. Zusätzlich muss
für jeden Nutzer genau eine endliche, strikt positive $\rho_u$ vorliegen.
Grenzfälle: Bei gleichem $\rho_u=\rho$ gilt $W_\mathrm{MMSE}=W_\mathrm{RZF}$
mit $\alpha=U/\rho$, für $\rho\to\infty$ also ZF. Für $\rho\to0$ wird
$\widetilde W\approx\bar H^H\mathrm{diag}(\sqrt{\rho_u})/U$; jede Spalte
zeigt in Richtung des Matched-Filters $h_u^H[k]$. Bei ungleichen $\rho_u$ und
hoher SNR strebt $\widetilde W$ gegen
$\bar H^{+}[k]\,\mathrm{diag}(\rho_u^{-1/2})$: Nach der gemeinsamen Normierung
erhalten alle Nutzer dieselbe SINR. Diese Form gleicht also SINRs an und
verschiebt Leistung zum schwächeren Nutzer; eine höhere Summenrate als ZF ist
damit nicht verbunden (Vergleich im Protokoll, Abschnitt 7.26).

In der Laufzeit wählt `DlMuMimoRuntimePrecoder::MMSE` den Precoder; die
Konfiguration braucht dann `userReferenceSnr`, eine Funktion
$\rho_u=f(\text{Nutzerkanal})$. `SionnaDlMuMimoScheduler` setzt sie auf sein
Linkbudget: RU-Sendeleistung der aktuellen Kanalbreite, RX-Gewinn der
Station, Widebandverlust und Rauschzahl. Dieselbe Funktion liefert die
SNRs der `IDEAL_CSI`-Ratenwahl, sodass Ratenwahl und PHY denselben Precoder
verwenden. Im MU-Monolithen wählt `precoding=mmse` diesen Pfad.

### 5.15 HE-Downlink-MU-Spectrumintegration der Unterphase 4.4

`SetDlMuMimoState` übernimmt einen wertbasierten Downlink-Snapshot und dessen
gemeinsamen Precoder. Der Adapter hält diesen Zustand je Sender-Node-ID: Eine
Installation ersetzt nur den Zustand ihres AP, sodass mehrere APs auf einem
Kanal unabhängige MU-Gruppen führen. Ebenso gilt
`SetDownlinkTransmissionSnapshot` je Sender, und der HE-SU-Precoder lässt sich
mit `SetPrecodingMatrix(txNodeId, W)` je Sender setzen. Der Aufruf ohne Node-ID
setzt einen Standardprecoder für alle Sender ohne eigenen; `Clear…()` ohne
Node-ID entfernt Standardprecoder, alle Snapshots beziehungsweise alle
MU-Zustände, die Varianten mit Node-ID nur den des Senders. Bei der Berechnung
einer Empfangs-PSD sucht der Adapter MU-Zustand, Übertragungskanal und
SU-Precoder des tatsächlichen Senders der PPDU. Vor der atomaren Installation werden numerische
Dimensionen, Zeit-/Nutzerordnung und Precoder geprüft. Zusätzlich müssen ein
gemeinsamer Sender, eindeutige Empfänger ohne Selbstverbindung und endliche
Widebandverluste vorliegen. Diese Installationsprüfung ersetzt nicht die
Array-/Normalisierungsprüfung des Protobuf-Deserialisierers; die direkte
numerische API bleibt für synthetische Referenzkanäle nutzbar.

Die installierte Gruppe gilt nur für ihre gerichteten AP-/Empfängerlinks und
tatsächlich adressierte PSDUs. Die MAC-Zieladresse wird eindeutig auf die STA-ID
abgebildet; RU, MCS und NSS stammen aus `WifiTxVector::HeMuUserInfoMap`.
Mithörer und andere Sender verwenden ihren physikalischen Cache-/Festkanalpfad
und ändern den installierten MU-Zustand nicht. Auch ein Teilnehmer einer zuvor
installierten Gruppe darf ein aktuell nicht an ihn adressiertes PPDU mithören.
Für diese Verbindungen muss deshalb ein physikalischer Kanal konfiguriert sein.

**Belegte Frequenzen.** Die Laufzeit-CFR verwendet das Sender-PSD-Gitter mit
78,125 kHz Abstand, abzüglich des abschließenden zusätzlichen Guardbins.
`HeRu::GetSubcarrierGroup` liefert die einzelnen belegten Teilspannen;
`HePhy::ConvertHeRuSubcarriers` bildet sie auf dieses Sendergitter ab.
RX-Bandindizes dürfen bei unterschiedlicher Betriebsbandbreite nicht zur
Indizierung des Sendespektrums verwendet werden.
Im EESM-Modus gehen Datentöne und Piloten gleich gewichtet in die Abstraktion
ein; im Default verwendet die BER-Abbildung nur die Datentöne der RU
(`HeDataToneMask`, Abschnitt 5.20). DC, Nulltöne, Guardtöne und andere RUs
werden immer ausgeschlossen. Dies modelliert keine gesonderten
Pilotschätzfehler. Für die belegte Tonmenge $K_u$ gilt im EESM-Modus

\[
 \gamma_{\mathrm{eff},u}=-\beta_{m_u}\log\left(
 \frac{1}{|K_u|N_{s,u}}\sum_{k\in K_u}\sum_s
 e^{-\gamma_{u,s}[k]/\beta_{m_u}}\right).
\]

Auch eine Vollband-RU benötigt eine explizite Tonauswahl. Die optionale Liste
`subcarrierIndices` darf nur in der direkten numerischen API leer bleiben und
bezeichnet dort wie bisher das gesamte übergebene Gitter. Im Laufzeitpfad ist
sie stets nicht leer. Doppelte oder außerhalb der CFR liegende Indizes werden
abgelehnt. Matrixdiagnostik bleibt auf dem vollständigen Gitter verfügbar;
nur die ausgewählten Töne gehen in die EESM-/PER-Reduktion ein.

**Leistung je RU.** Gleiche `HeRu::RuSpec`-Werte bilden eine Gruppe $g$. Auf
jedem Ton wird die Energie aller in dieser Gruppe aktiven Spalten berechnet:

\[
 E_g[k]=\sum_{j\in g}\sum_t |W_{t,j}[k]|^2,\qquad
 \rho_u=\frac{P_{\mathrm{RU}(u)}L_uG_{\mathrm{rx},u}}{N_u},\qquad
 \rho_{u,s}[k]=\frac{\rho_u}{E_{g(u)}[k]}.
\]

Dieser letzte Faktor wird konsistent in gewünschter Leistung, MMSE-Kovarianz
und Interferenz verwendet. Damit gilt
$\sum_{j\in g}P_g\|w_j[k]\|^2/E_g[k]=P_g$, auch für ungleiche Spaltennormen
und ungleiche RU-Leistungen. Relative Gewichte innerhalb einer RU bleiben
erhalten. Beim bisherigen Ein-Gruppen-Vertrag gilt $E_g[k]=N_{s,\mathrm{ges}}$,
also die bisherige Skalierung. Gruppenenergie muss auf jedem numerisch
ausgewerteten Ton endlich und positiv sein; vollständig abgeschaltete
Gruppenspalten werden explizit abgelehnt. Andere RUs gehen nicht in die
MMSE-Kovarianz oder IUI ein.

Der skalare SpectrumChannel-Pfadverlust liegt beim Eintritt bereits in der
PSD. RU-Leistung wird über die vom PHY verwendete umschließende RU-Bandspanne
auf dem Sendergitter integriert. Der Adapter rekonstruiert die AP-RU-Leistung
und wendet pro Snapshotnutzer dessen Widebandverlust und Empfangsgewinn an.
Rauschen verwendet die nominelle ns-3-RU-Bandbreite, 290 K und die konsistente
PHY-Rauschzahl. Die skalare Nutzdatenleistung ist

\[
 P_{\mathrm{eq},u}=\gamma_{\mathrm{eff},u}N_u/G_{\mathrm{AWGN},u}.
\]

Nur die RU-Bandspanne des aktuellen Nutzers wird auf diese Leistung skaliert;
der nachgelagerte PHY-Empfangsgewinn wird vorher herausgerechnet. Außerhalb
der RU wird auf anderen belegten RUs die tatsächliche Energie
$\sum_{j\in g}|H[k,0,:]w_j[k]|^2/E_g[k]$ verwendet. Unbelegte
Spektralmaskenbins verwenden die Gleichleistungs-Antennenannahme. Eine Nutzdaten-SINR darf
nicht alle fremden Interferenzbänder skalieren.

**Gemeinsame Präambel und Mithörer.** Nur die adressierte
`HePpdu::PSD_HE_PORTION` verwendet die MU-Nutzdatenabstraktion. Die gemeinsame
`PSD_NON_HE_PORTION` enthält keine IUI- oder MCS-Beta-Kompression. Als
explizites physikalisches Modell gelten gleiche Leistung je TX-Antenne und
die erste RX-Verzweigung:

\[
 G_{\mathrm{common}}[k]=\frac{1}{N_{\mathrm{tx}}}\sum_t|H[k,0,t]|^2.
\]

Die vorhandene PHY-Verarbeitung behandelt anschließend Empfangsgewinn und
skalare Diversity. ns-3.40 sendet die Nicht-HE-Portion mit 312,5 kHz Abstand;
die installierte HE-CFR besitzt 78,125 kHz Abstand. Bei gleichem Zentrum und
Bandumfang wird jeder vierte CFR-Eintrag am entsprechenden Frequenzzentrum
verwendet. Gleich aufgelöste Cache-CFR bleiben ebenfalls zulässig.
Der physikalische HE-MU-Pfad für Mithörer verwendet dieselbe
Gleichleistungsannahme. Dies modelliert kein separates Präambel-Beamforming
und keine räumliche Kovarianz fremder MU-Interferenz. Gemeinsame Portionen und
Mithörer erhalten kein MU-Payload-CFR-Tag. Die HE-Portion umfasst im
ns-3-Spektrumpfad auch HE-Training; eine weitere feldweise Trennung wird hier
nicht eingeführt.

Inkonsistente Metadaten adressierter installierter Teilnehmer werden weiterhin
abgelehnt. HE-SU und die bisherigen numerischen 1x1-/Precoderverträge bleiben
kompatibel. EHT-MU und EHT-TB werden weiterhin abgelehnt. Die Gruppenrechnung
wird noch pro Empfänger ausgeführt; diese quadratische Adapterarbeit bleibt
eine bekannte Leistungsgrenze. Scheduler und Helperinstallation beschreiben
die Abschnitte 5.22 und 6.8.

### 5.16 Laufzeit-CSI und Scheduler-Schnittstelle der Unterphase 4.5

DlMuMimoRuntime bildet eine schmale, wertbasierte Brücke zwischen dem
vorhandenen ns-3-MultiUserScheduler und dem Phase-4.4-Spectrumadapter. Ein
Auswahlaufruf übernimmt dessen DlMuInfo einschließlich
WifiTxParameters::m_txVector, HeMuUserInfoMap und WifiPsduMap. Eine explizite
Menge von DlMuMimoStaUserBinding trennt weiterhin STA-ID und stabile
Kanalnutzer-ID. PSDU-, HE-MU-TxVector- und Binding-Menge müssen identisch sein;
jede PSDU muss existieren.

Der Laufzeitschlüssel lautet

\[
  K=\left(n_{\mathrm{AP}},d,
    \{(u,\mathrm{STA},\mathrm{RU},N_{\mathrm{SS}})\}\right).
\]

Die Nutzerfolge in \(K\) ist unabhängig von der Eingabereihenfolge streng
nach stabiler Nutzer-ID sortiert. Unterphase 4.5 akzeptiert nur
WIFI_PREAMBLE_HE_MU, Downlink, einen Stream und eine Empfangsantenne je Nutzer
sowie mindestens zwei Nutzer pro Gruppe; seit 6.9 gilt $N_\mathrm{SS}=N_r$ je
Nutzer (Abschnitt 5.27). Die ausgewählten Nutzer müssen
dieselbe RU belegen. Der Scheduler erhält diese geordnete Auswahl über
DlMuMimoRuntimeSelection::GetUsers; nur ein anschließend ausgegebenes DlMuInfo
mit exakt denselben STA-IDs, RUs und NSS kann den Zustand durch Lookup oder
Install treffen. So bleiben interne WifiTxParameters-Informationen im
Scheduler und werden nicht nachträglich teilweise gefiltert.

Die feste Gruppierung übernimmt eine explizite Nutzermenge, ignoriert deren
Eingabereihenfolge und verwendet danach die unveränderte ZF- oder explizite
RZF-Fabrik aus Unterphase 4.3. Die alternativ explizit wählbare
MINIMUM_CORRELATION-Gruppierung untersucht alle Teilmengen der angeforderten
Größe in lexikographischer Reihenfolge. Für eine Gruppe \(G\) ist die
ausgegebene Metrik

\[
  \mu(G)=\max_{u\ne v\in G}
  \frac{\left|\sum_{k,t}H_u[k,0,t]H_v^*[k,0,t]\right|}
       {\sqrt{\sum_{k,t}|H_u[k,0,t]|^2}
        \sqrt{\sum_{k,t}|H_v[k,0,t]|^2}}.
\]

Nur Nutzer mit identischer RU kommen gemeinsam in Frage. Überlastete,
rangdefiziente oder anderweitig von der Phase-4.3-Fabrik abgelehnte Gruppen
werden verworfen. Gewählt wird die verbleibende Gruppe mit kleinstem
\(\mu\); innerhalb \(10^{-15}\) gleicher Metriken entscheidet die
lexikographische Nutzer-ID-Folge. Gibt es keine belegbare Gruppe, wird kein
Zustand erzeugt. Der fertige ZF-/RZF-Precoder behält
\(\lVert W[k]\rVert_F^2=|G|\) und damit die gesamte AP-Leistung.

Für den tatsächlichen Sendezeitpunkt \(t_{\mathrm{tx}}\) wird unverändert der
Phase-3-Vertrag MimoCsiTimingConfiguration::ResolveCsiTimestamp benutzt:

\[
 t_{\mathrm{csi}}=
 \begin{cases}
   t_{\mathrm{tx}}-t_{\mathrm{fb}}, & T_{\mathrm{upd}}=0,\\
   T_{\mathrm{upd}}\left\lfloor
     \dfrac{t_{\mathrm{tx}}-t_{\mathrm{fb}}}{T_{\mathrm{upd}}}
   \right\rfloor, & T_{\mathrm{upd}}>0.
 \end{cases}
\]

Snapshot und alle Nutzer müssen exakt diesen gerichteten CSI-Zeitpunkt
tragen. Auswahl und Diagnose speichern \(t_{\mathrm{csi}}\),
\(t_{\mathrm{tx}}\), CSI-Alter, Aktualisierungsintervall und Rückmeldedauer.
Ein Lookup für einen anderen Sendezeitpunkt, eine andere Gruppe, AP, RU, NSS
oder Richtung schlägt fehl. Pro Schlüssel bleibt der neueste Zustand
erhalten; ein älterer Ersatz sowie verschiedene CFRs unter derselben
CSI-Identität werden atomar abgelehnt.

DlMuMimoFeedbackRepresentation unterscheidet vollständige perfekte
MU-Kanalschätzung, quantisierte MU-Kanalschätzung und einen rekonstruierten
SU-Precoder. Unterphase 4.5 unterstützte nur PERFECT_CHANNEL; seit
Unterphase 6.6 ist QUANTIZED_CHANNEL unterstützt (Abschnitt 5.25). Ein
rekonstruierter SU-Precoder wird weiter abgelehnt, weil er keine vollständige
Mehrnutzer-CFR ist. Install prüft zuerst den vollständigen Laufzeitschlüssel und
Zeitpunkt und übergibt erst danach genau den gespeicherten Snapshot und
Precoder an SionnaSpectrumPropagationLossModel::SetDlMuMimoState.

Alle Fehler der neuen wertbasierten API sind std::invalid_argument mit dem
Präfix DlMuMimoRuntime. Konstruktion, Auswahl und Lookup prüfen Konfiguration,
Richtung, Zeit, Endpunkte, Nutzer-, STA-ID-, PSDU-, RU- und NSS-Mengen,
Frequenz-/Antennendimensionen, Endlichkeit, Last und Rang vor einer
Zustandsänderung. Protocol Buffers, Serialisierung, Batching, Rohkanalcache,
ZMQ, Server, Sionna RT, SU-Helper, EESM/PER und der Spectrum-Rechenpfad
bleiben unverändert. Den konkreten Scheduler beschreibt Abschnitt 5.22.
Den periodischen Sounding-Ablauf übernimmt der Scheduler (Abschnitt 5.26);
EHT und ein UL-Trigger-Scheduler sind nicht implementiert.

### 5.17 Gemeinsame Uplink-ZF-/MMSE-Detektion der Unterphase 4.7

Der gerichtete Uplink-Snapshot enthält je Nutzer genau einen Sendekanal

\[
  h_u[k]\in\mathbb C^{N_{\mathrm{rx,AP}}\times1}.
\]

Alle Nutzer enden am selben AP, besitzen dasselbe Frequenzraster und denselben
CSI-Zeitstempel. Unterphase 4.7 nimmt ausdrücklich ideale Zeit- und
Frequenzsynchronisation, eine Sendeantenne und den lokalen Stream null je
Nutzer an. Die Bindung an HE-TB-Trigger und tatsächliche gleichzeitige
PHY-Empfänge beschreibt Abschnitt 5.18; mehrere Nutzerstreams und
Synchronisationsfehler sind nicht modelliert.

Die nutzerspezifische Referenz-SNR

\[
  \rho_u=\frac{P_{\mathrm{tx},u}10^{-L_u/10}}{N_{\mathrm{AP}}}
\]

enthält Sendeleistung, Wideband-Pfadverlust und AP-Rauschleistung genau
einmal. `UlMuMimoUserSnr` übergibt diese Werte getrennt; es gibt keine
Gruppenmittelung oder gemeinsame Leistungsnormierung. Die HE-Abstraktion
trägt dafür je Nutzer einen eigenen `WifiLinkBudgetResult`. Der im Snapshot
separat sichtbare Pfadverlust wird im Numerikkern nicht erneut angewendet.
Mit

\[
  H_{\mathrm{UL}}[k]=[h_0[k],\ldots,h_{U-1}[k]]
\]

lautet das rausch-normalisierte Signalmodell

\[
  y[k]=\sum_u\sqrt{\rho_u}\,h_u[k]x_u[k]+n[k],
  \qquad E[nn^H]=I.
\]

Der ZF-Detektor verlangt \(U\leq N_{\mathrm{rx,AP}}\) und vollen
numerischen Rang auf jedem Subcarrier. Mit derselben relativen
Standardrangschwelle \(10^{-12}\) wie die bisherigen SVD-Kerne werden seine
Kombinierer als Spalten von

\[
  F_{\mathrm{ZF}}[k]
    =H_{\mathrm{UL}}[k]
      \bigl(H_{\mathrm{UL}}^H[k]H_{\mathrm{UL}}[k]\bigr)^{-1}
\]

mittels dünner Jacobi-SVD berechnet. Überlast oder Rangverlust werden vor
einem Ergebnis als `std::invalid_argument` abgelehnt. Das lineare MMSE bleibt
auch für rangdefiziente Gruppen definiert:

\[
  R[k]=I+\sum_v\rho_v h_v[k]h_v^H[k],
  \qquad f_u[k]=R^{-1}[k]h_u[k].
\]

Für beide Detektoren werden die nicht beliebig normierten Kombinierer
vollständig ausgewertet:

\[
  D_u[k]=\rho_u|f_u^H[k]h_u[k]|^2,
\]

\[
  I_u[k]=\sum_{v\ne u}\rho_v|f_u^H[k]h_v[k]|^2,
  \qquad N_u[k]=\lVert f_u[k]\rVert_2^2,
\]

\[
  \gamma_u[k]=\frac{D_u[k]}{I_u[k]+N_u[k]}.
\]

Damit bleiben insbesondere Nah-Fern-Leistungen dem verursachenden Nutzer
zugeordnet. Für einen Nutzer reduzieren ZF und MMSE auf
\(\gamma=\rho\lVert h\rVert_2^2\) und reproduzieren den vorhandenen
SU-SIMO-/MRC-Grenzfall.

`HeUlMuMimoLinkAbstraction` komprimiert ausschließlich die SINRs des
jeweiligen Nutzers mit der gewählten Effective-SINR-Abbildung (ein Beta nur
im EESM-Modus) und fragt anschließend das
vorhandene `ErrorRateModel` mit dessen `WifiTxVector` und Paketgröße ab.
STA-ID, MCS, Paketlänge, Link Budget, effektive SINR und PER bleiben damit
nutzerweise getrennt. Diese wertbasierte API installiert keinen PHY-Zustand.

Vor jeder Rechnung werden Uplinkrichtung, stabile Nutzerordnung, gemeinsamer
AP und Empfangsarray, Zeitstempel, Frequenzraster, CFR-Endlichkeit,
Ein-Stream-Grenze, vollständige Zuordnungen, getrennte endliche SNRs und
gegebenenfalls ZF-Rang geprüft. Snapshot und Eingaben werden nur gelesen.

### 5.18 HE-TB-/Triggerintegration der Unterphase 4.8

`HeUlMuMimoPhyAdapter` bildet die schmale Grenze zwischen ns-3-Wi-Fi-PHY-
Objekten und dem wertbasierten Uplinkkern. Der Aufrufer übergibt den
dekodierten `CtrlTriggerHeader`, dessen PPDU-UID, stabile Bindungen
\((u,\mathrm{STA-ID},n_\mathrm{tx})\), den gerichteten
Uplink-Snapshot sowie die am AP beobachteten `HePpdu`-Empfangsintervalle.
Zulässig sind ausschließlich HE-Basic-Trigger und davon ausgelöste
`WIFI_PREAMBLE_HE_TB`-PPDUs mit derselben UID. RU, MCS und NSS stammen
ausschließlich aus den User-Info-Feldern des Triggers; das entspricht der
ns-3-HE-TB-Semantik, bei der der AP diese nicht selbsttragenden PHY-Angaben
aus seinem TRIGVECTOR ergänzt.

Für das explizite ideale Empfangsintervall
\([t_0,t_1)\) und eine RU \(r\) lautet die tatsächlich gemeinsam detektierte
Nutzermenge

\[
  \mathcal A_r =
  \left\{u\;\middle|\;
    \mathrm{uid}_u=\mathrm{uid}_\mathrm{TF},
    \mathrm{RU}_u=r,
    t_{\mathrm{start},u}=t_0,
    t_{\mathrm{end},u}=t_1
  \right\}.
\]

Der Adapter konstruiert für jede nichtleere Menge \(\mathcal A_r\) einen
unveränderten, nach Nutzer-ID geordneten Teilsnapshot und ruft genau einmal
`HeUlMuMimoLinkAbstraction` auf. Nutzer verschiedener RUs gehen nie in
dieselbe Interferenzkovarianz ein. Ein im Trigger angekündigter Nutzer ohne
PPDU erscheint in `GetMissingStaIds()`; ein gültiges HE-TB-PPDU mit
abweichendem Start oder Ende erscheint in
`GetNonSimultaneousStaIds()`. Beide Kategorien bleiben aus jedem
Detektionszustand ausgeschlossen. Unbekannte oder doppelte STA-IDs, falsche
Sender-/AP-Knoten, andere Trigger-UIDs, falsche Präambeln, ungültige Leistung
oder Dauer, Antennendimensionsfehler und im EESM-Modus fehlende MCS-Betas
brechen atomar als
`std::invalid_argument` ab.

Je tatsächlich teilnehmendem Nutzer berechnet der Adapter das Link Budget mit
der Bandbreite seiner RU und reicht Paketgröße, belegte CFR-Töne und
Trigger-TxVector an die bestehende nutzerweise Effective-SINR-/PER-Abbildung
weiter.
Für eine nachfolgende skalare SpectrumWifiPhy-Einkopplung steht analog zum
Downlink die äquivalente Empfangsleistung

\[
  P_{\mathrm{eq},u} =
    \frac{\gamma_{\mathrm{eff},u}N_{\mathrm{AP},u}}
         {G_{\mathrm{div},u}}
\]

bereit. \(N_{\mathrm{AP},u}\) enthält thermisches Rauschen, RU-Bandbreite und
Rauschzahl genau einmal; \(G_{\mathrm{div},u}=N_{\mathrm{rx,AP}}\) korrigiert
nur den zusätzlichen AWGN-Diversityfaktor des ns-3-ErrorRateModel. Die
matrixwertige gewünschte Leistung, Inter-User-Interferenz, Rauschverstärkung,
SINR und PER bleiben zusätzlich vollständig im Gruppenergebnis erhalten.

### 5.19 Phase-5-Messvertrag

Der vollständige Vertrag der Phase-5-Werkzeuge (EESM-Kalibrierung,
Kanalstudien, Cache/IPC, R1–R5, Provenienz) steht in
[doc/phase5-messvertrag.md](phase5-messvertrag.md). Für das Modell gilt:
Die AWGN-Korrektur $\delta_c$ und das Beta des kalibrierten Piloten werden nur
bei exakt passendem `HeAwgnCalibrationKey` (MCS, BCC/LDPC, Bytezahl, NSS,
RX-Antennen, Kanalbreite, GI) und nur im EESM-Modus angewendet. Sonst bleibt der
ErrorRateModel-Pfad unverändert. Es gibt keine allgemeinen Default-Betas.

### 5.20 Allgemeine HE-Abstraktion durch gemittelte uncodierte BER

Diese vollständige Unterphase macht `MEAN_UNCODED_BER` zum Default für die
unterstützten HE-Datenpfade: 1x1, SU Spatial Multiplexing, festes Precoding,
MRT/SVD, Downlink MU und Uplink MU. Antennenzahl, NSS, Stationszahl,
Bandbreite und Ausrichtung beeinflussen weiterhin Kanal, Leistungsaufteilung,
Precoding und Detektor. Die anschließende Abbildung braucht weder Beta noch
szenariospezifische Fitparameter. Die gemeinsamen numerischen Funktionen
liegen in `model/he-effective-sinr-mapping.{h,cc}`.

Zuerst berechnet der bestehende Empfänger je Nutzer die Symbol-SINRs
$\gamma_{u,s}[k]$ nach räumlicher Verarbeitung. Danach gilt

\[
 b_{u,s}[k]=b_M(\gamma_{u,s}[k]),\qquad
 \overline b_u=\frac{1}{K_uS_u}\sum_{k,s}b_{u,s}[k],\qquad
 \gamma_{\mathrm{eff},u}=b_M^{-1}(\overline b_u).
\]

$K_u$ enthält ausschließlich zugeteilte Datentöne. Alle ausgewählten Töne
und Streams tragen bei gleichem MCS gleich viele codierte Bits und erhalten
daher gleiches Gewicht. Leistungsgewichtung würde starke Samples überbewerten.
MU-Nutzer werden getrennt gemittelt. Kanalmatrizen oder Antennenleistungen
werden vor dem Detektor nicht gemittelt; Rang und Rauschverstärkung bleiben
in seinen SINRs erhalten.

Die SINR ist $E_s/N_0$, nicht uncodiertes $E_b/N_0$. Für BPSK und QPSK:

\[
 b_2(\gamma)=\tfrac12\operatorname{erfc}(\sqrt\gamma),\qquad
 b_4(\gamma)=\tfrac12\operatorname{erfc}(\sqrt{\gamma/2}).
\]

Für Gray-codiertes quadratisches QAM mit $A=\sqrt M$ und $p=\log_2 A$
verwendet der Mapper die vollständige AWGN-BER-Reihe:

\[
 b_M(\gamma)=\frac{2}{Ap}\sum_{j=1}^{p}
 \sum_{i=0}^{A-A/2^j-1}
 (-1)^{\lfloor i2^{j-1}/A\rfloor}
 \left(2^{j-1}-\lfloor i2^{j-1}/A+1/2\rfloor\right)
 Q\left((2i+1)\sqrt{3\gamma/(M-1)}\right).
\]

Die veröffentlichte $E_b/N_0$-Form wird dabei mit $\gamma/\log_2M$ ausgewertet.
Dies sind Konstellationskoeffizienten, keine Kalibrierwerte. MCS 0 verwendet
BPSK; 1/2 QPSK; 3/4 16-QAM; 5/6/7 64-QAM; 8/9 256-QAM; 10/11 1024-QAM.
MCS mit gleicher Modulation teilen dieselbe BER-Kurve. Codeart und Coderate
wirken anschließend im vorhandenen ns-3-Fehlermodell. MCS 10/11 verwenden
LDPC; die Abstraktion erweitert keine PHY-Codierungskombinationen.

Die Konstellationskoeffizienten werden einmal vorab berechnet und gleiche
Gaussian-Tail-Terme zusammengefasst. Die Summen verwenden kompensierte
Addition. Alle Eingaben müssen endlich und nichtnegativ sein, die Sammlung
nichtleer. $b_M(0)=1/2$ wird exakt zurückgegeben. Identische SINRs werden direkt
zurückgegeben. Die inverse Suche führt 80 Bisektionsschritte in
$x=\log(1+\gamma)$ zwischen Eingabeminimum und -maximum aus. Falls alle BERs
numerisch zu null unterlaufen, ist das endliche Minimum der konservative
Rückgabewert. Bei sonstigen Eingaben liegt die effektive SINR ebenfalls
zwischen Minimum und Maximum.

Zwei gleich gewichtete BPSK-Samples mit 10 dB und 0 dB haben BERs von rund
0,00039 Prozent und 7,86 Prozent. Der Mittelwert 3,93 Prozent entspricht
1,8928 dB effektiver SINR. Lineare SINR-Mittelung ergäbe 7,40 dB.
Ein sehr guter Stream kann den Fehlerbeitrag eines schwachen Streams somit
nicht beliebig ausgleichen. Dies beweist keine exakte Gleichheit der
codierten Paketfehlerraten in beiden Kanälen.

Für eine direkte Paketberechnung gilt unverändert

\[
 PER_u=1-\mathrm{ErrorRateModel::GetChunkSuccessRate}
 (MCS_u,\mathrm{TxVector}_u,\gamma_{\mathrm{eff},u},8L_u,N_{\mathrm{rx},u}).
\]

Die Formel $1-(1-\overline b_u)^{8L_u}$ wird ausdrücklich nicht für codierte
PER verwendet. $\overline b_u$ ist eine Diagnose vor FEC, keine residuale
Decoder-BER. Die PHY behält ihre MPDU- und Interferenz-Chunk-Fenster bei.

**Datentöne und PHY-Einkopplung.** `HeDataToneMask` wählt SU-Vollband oder
die jeweilige MU-RU, ohne Piloten, DC und Guards. Die unabhängige Referenz
`data/he_data_tone_reference.json` wurde mit MATLAB WLAN Toolbox R2026a,
`wlanHEOFDMInfo('HE-Data',...)`, für alle 254 RU-Größen/-Positionen bei
20/40/80/160 MHz erzeugt. Vollband zählt 234/468/980/1960 Datentöne;
26/52/106/242/484/996/2x996-Ton-RUs zählen 24/48/102/234/468/980/1960.
Für 2x996 schließt die Auswahl auch die inneren 80-MHz-DC-/Guard-Lücken aus.
Numerische APIs ohne physikalisches Tonlayout behandeln ihre übergebenen
Samples als Datensamples. Der UL-Adapter filtert bekannte FFT-/Spectrumgrids
auch bei expliziten Teilmengen; vollständige belegte RU-Listen anderer Grids
werden nach Tonposition gefiltert. Kleine explizite Listen ohne physikalisches
Grid sind bereits ausgewählte numerische Datensamples. Bei einer 160-MHz-AP-PHY
mit oberem primären 80-MHz-Segment übergibt der UL-Aufrufer zusätzlich den
`apPrimary20Index`; dessen Default null erhält bestehende Aufrufe.

Bei allgemeinem 1x1 installiert der Spectrumadapter automatisch einen
empfängerlokalen `HeBerErrorRateModel`-Wrapper. Dieser speichert Datenton-SNRs
pro PPDU, skaliert sie für jeden skalaren Interferenzzustand mit
$\gamma_{\mathrm{scalar,chunk}}/\gamma_{\mathrm{scalar,snapshot}}$, berechnet
die BER-Abbildung erneut und delegiert die native Chunk-Bitzahl an das
vorhandene Fehlermodell. Header und CCA behalten die physikalische 1x1-PSD.
Snapshots laufen eine Nanosekunde nach dem PPDU-Ende aus, damit EndOfMpdu
noch Zugriff hat. Der Trace `MappingApplied` meldet PPDU-UID, mittlere BER,
effektive SINR, codierte Chunk-Erfolgswahrscheinlichkeit und Bitzahl.
Die Helper-Konfiguration überträgt die passende Empfängerrauschzahl;
direkte Spectrumadapter-Aufrufer müssen sie weiterhin passend zur PHY setzen.

Mehrantennen-SU/MU behalten die äquivalente Leistungsdarstellung und die
bisherige skalare externe Interferenzkonvention aus Abschnitt 5.8. Insbesondere
wird ns-3s zusätzlicher AWGN-Diversitätsfaktor weiterhin herausgerechnet,
weil der Detektor bereits kombiniert. Externe Interferenz wird bei diesen
Pfaden nicht noch einmal in den ursprünglichen Ton-SINRs ausgewertet.

**Kompatibilität.** Die Enumwerte EESM=0 und MUTUAL_INFORMATION=1 bleiben
stabil; MEAN_UNCODED_BER=2 und LEGACY_SISO=3 werden ergänzt. Ein Beta alleine
ändert das ausgewählte Modell nicht. Nur explizites EESM verlangt für jeden
verwendeten MCS ein Beta; bisherige EESM-Tonauswahl und Zahlenreferenzen bleiben
erhalten. `LoadHeCalibrationProfile` wählt ausdrücklich EESM und behält alle
engen Pilotprofil-, Offset- und Installationsprüfungen. Allgemeiner Modus
wendet keine EESM-AWGN-Offsets an. `LEGACY_SISO` ist auf 1x1 beschränkt und
behält den früheren skalaren PHY-Payloadpfad ohne allgemeinen Wrapper.
Mutual Information als PER-Selector bleibt unimplementiert und abgelehnt.
Der Selector wird durch Helper, Adapter und Rekonstruktion bei Konfigurations-
ersatz weitergegeben. Die eingefrorenen EESM-Beispiele wählen EESM ausdrücklich.

**Validierung und Grenzen.** Die neue Suite `he-effective-sinr-mapping`
prüft die BPSK-/QPSK-Formen, alle QAM-Ordnungen gegen unabhängige
Gray-Decision-Region-Integration, inverse Eigenschaften und AWGN-Parität der
22 unterstützten MCS/Codierungspaare (BCC 0–9, LDPC 0–11) bei 32/1200 Byte.
Beta-freie SU-Fälle umfassen ausgewogene/ungleiche Streams, Rangverlust,
MRT, SVD und festes Precoding; DL/UL-MU prüfen getrennte Nutzer und
orthogonale/interferierende Kanäle. Die nativen PHY-Suiten prüfen automatische
1x1-Installation, Headerempfang, unterschiedliche PSDU-Längen/GI,
Snapshotbereinigung, skalare Interferenz, explizites Legacy-1x1 sowie
DL/UL-Datentonauswahl und die bestehende Diversitätskompensation.

Das Beispiel `ns3_wifi_ber_mapping` gibt Selector, mittlere uncodierte BER,
effektive SINR und codierte PER als CSV aus. Gegen den vorhandenen unabhängigen
MCS-0/BCC/32-Byte/1x1-Pilot ohne Fit/Offset ergibt der allgemeine Modus:

| Referenz | Punkte | Mittlerer absoluter PER-Fehler | Größter absoluter Fehler |
|---|---:|---:|---:|
| AWGN | 5 | 0,104106 | 0,215098 |
| Frequenzselektiv | 15 | 0,122673 | 0,438636 |

Diese Zahlen beschreiben nur diesen Pilot. Sein kalibriertes EESM-Profil hat
weiterhin seine eigenen train/validation-Ergebnisse und wird unverändert
regressionsgeprüft. Weder dessen Fehlergrenze noch die obigen Werte sind eine
universelle Abnahmegrenze. Abnahme stützt sich auf Mathematik, AWGN-Parität
und konsistente SU/MU-Anwendung.

Die gemeinsame Regel ist eine parameterfreie allgemeine Näherung mit den
bestehenden ns-3-AWGN-Kurven. Sie setzt Gaussian-äquivalente Störungen nach
Detektion voraus und komprimiert Bitzuverlässigkeit zu einem Mittelwert.
Fehlerpositionen, Korrelationen, vollständige Soft-Information und Codewörter
bleiben unmodelliert. Sie ergänzt weder unvollkommene Kanalschätzung noch
räumliche/frequenzabhängige Kovarianz externer Interferenz. Antennen- oder
Stationszahlen benötigen keine neuen Mappingparameter, garantieren aber keine
gleichmäßige absolute PER-Genauigkeit. Allgemeine EESM-Tabellen oder gepoolte
MCS-/Codierungsfamilien-Fits und ein umfassendes Profilsystem bleiben spätere
Arbeit.

Quellen: [exakte AWGN-BER-Ausdrücke](https://www.mathworks.com/help/comm/ug/analytical-expressions-used-in-berawgn-function-and-bit-error-rate-analysis-app.html),
[HE-OFDM-Toninformation](https://www.mathworks.com/help/wlan/ref/wlanheofdminfo.html),
[HE-Codierungsbedingungen](https://www.mathworks.com/help/wlan/ref/wlanhesuconfig.html).
[Halperin et al.](https://www.halper.in/pubs/comm356s-halperin.pdf) motivieren die
BER-Mittelung über Subcarrier/MIMO-Streams für 802.11n; daraus folgt keine
HE-/MU-Genauigkeitsgarantie.

### 5.21 Reziproker HE-Rückkanal für TCP-ACKs (9. November 2026)

Das MU-Performanzbeispiel bietet `reversePath=reciprocal-he` als neuen Default
und `reversePath=legacy24` als explizite Vergleichsoption. Der Shellparameter
heißt `REVERSE_PATH`. Im HE-Modus sendet jede STA genau einen Stream mit
HE-Minstrel, MCS 0–9, und der nativen A-MPDU-Aggregation (Mehrantennen-STAs
bis zu $N_r$ Streams ohne Precoding, Abschnitt 5.27). Der AP verwendet
alle vorhandenen Empfangsports im bestehenden MMSE-Kern; bei einem Stream ist
dies MRC-äquivalent. Leistungs-, Rauschzahl-, Datenton- und BER-Verträge aus
den vorigen Abschnitten bleiben erhalten.

`SionnaPropagationCache::ConfigureReciprocalStar(apNodeId, staNodeIds)` aktiviert
vor dem ersten Lookup ausdrücklich ideale Portreziprozität. AP und STAs müssen
verschiedene, eindeutige IDs besitzen. Die Konfiguration ist standardmäßig
inaktiv und verändert keine bisherigen Aufrufer. Alle AP/STA-Lookups werden
vor Cachezugriff und RPC auf AP→STA kanonisiert, auch bei einer ersten
Uplinkübertragung. Rückwärts gerichtete P2MP-Nebeneinträge anderer Anfragen
können einen kanonischen AP-Kanal nicht ersetzen. Das gemeinsame Serverarray
und das IPC-Format bleiben unverändert.

Für jede gültige AP→STA-Matrix gilt im selben Frequenzraster:

\[
H_{\mathrm{UL}}[k]=H_{\mathrm{DL}}[k]^T.
\]

Es wird transponiert, nicht komplex konjugiert. Ein 1×N-Downlink wird zum
N×1-Uplink; Portmuster und Ausrichtungen bleiben an die physischen Ports
gleich gebunden. Der skalare Verlust, die Laufzeit, Normierung und bestehende
Kohärenz-/Cachegültigkeit werden unverändert übernommen. Neue Simulatorzeiten
verwenden den jeweils gültigen AP-Kanaleintrag, keinen festgehaltenen alten
CSI-Zustand. Deaktiviertes Caching behält keine abgeleiteten Rückkanäle.

Die SU-Spectrumberechnung kann den konfigurierten Downlink-Precoder pro
Empfang auslassen (`useConfiguredPrecoder=false`). Dies verändert weder den
gespeicherten MRT-/SVD-Precoder noch den MU-Zustand. Der Rückkanal wird mit
einer TX-Antenne und N AP-RX-Antennen validiert. Die bereits vorhandene
Division der äquivalenten Empfangsleistung durch den nativen AWGN-
Diversitätsfaktor N verhindert doppelten Kombinationsgewinn: bei acht
Einheitskoeffizienten ist die numerische SINR achtmal die Referenz-SNR, die
äquivalente PSD vor ns-3s Diversitätsfaktor enthält diesen Faktor nicht erneut.

Der kleine native Patch `ns-3.40-minstrel-he-mcs-list.patch` begrenzt die
Initialisierung auf die tatsächliche lokale HE-MCS-Liste. Damit funktioniert
die STA-MCS-9-Grenze ohne den bisherigen Zugriff auf zwölf vorausgesetzte
Einträge. Rate-Lernen und Retryregeln ändern sich dadurch nicht.

**Grenzen.** Dies ist ein ideal reziprokes AP/STA-Modell, keine unabhängige
Uplink-Raytracing-Messung. STA-zu-STA-Mithören und Nicht-HE-Kontrollrahmen
verwenden weiter die skalare Kompatibilitätsnäherung. Uplink-HE-Mithörer
umgehen deshalb die adressierte MIMO-Dimensionsprüfung. Globale Serverarrays,
EDCA/TXOP, Downlink-Gruppierung und -Raten, BlockAck-Sequenz, Aggregationslimits
und das separate BAR-Zeitbudgetproblem werden nicht verändert. Insbesondere
entsteht kein Trigger-Uplink-Scheduler. `legacy24` erhält den früheren
24-Mbit/s-TCP-ACK-Pfad; Vergleiche benötigen identische Quellen und Serverparameter.
`config.txt` protokolliert Modus, STA-Datenratenpolitik und Reziprozitätsannahme.

### 5.22 Downlink-MU-Scheduler: Gruppierung und Ratenwahl

`SionnaMimoHelper::InstallDownlink` erzeugt einen `SionnaDlMuMimoScheduler`
(`model/sionna-dl-mu-mimo-scheduler.{h,cc}`, TypeId
`ns3::SionnaDlMuMimoScheduler`, abgeleitet von `MultiUserScheduler`) und
aggregiert ihn an die AP-MAC. Er entscheidet bei jedem Kanalzugriff zwischen SU
und HE-DL-MU und verbindet die Entscheidung mit dem Spectrumadapter.
`InstallDownlink` liefert ihn als `Ptr<MultiUserScheduler>`; ein `DynamicCast`
erreicht die Schnittstelle:

| Name | Art | Bedeutung |
| --- | --- | --- |
| `Scheduling` | Attribut (Enum) | `MU`, `MU_ADAPTIVE` oder `SU_ROUND_ROBIN`; Standard `MU` |
| `RateControl` | Attribut (Enum) | `STATION_MANAGER` oder `IDEAL_CSI`; Standard `STATION_MANAGER` |
| `MuPpdus` | Attribut, nur lesbar | vorbereitete HE-MU-PPDUs (`GetMuPpduCount()`) |
| `RejectedGroups` | Attribut, nur lesbar | nach der Kandidatenwahl abgelehnte Gruppen (`GetRejectedGroupCount()`) |
| `Decision` | Tracequelle | `SionnaMimoDownlinkDecision` je Entscheidung, wie der optionale `diagnostic`-Callback |

`InstallDownlink` setzt Policy und Ratenquelle und prüft ihre Kombination;
eine spätere Änderung der Attribute umgeht diese Prüfung und ist nur vor
Simulationsbeginn vorgesehen. Entscheidungen werden nur gesammelt, wenn ein
Callback oder eine Tracesenke angeschlossen ist. Die Policies lauten:

- `SU_ROUND_ROBIN`: immer SU. Die Reihenfolge bestimmt die native
  ns-3-Warteschlange; eine eigene Round-Robin-Logik existiert nicht.
- `MU`: feste Gruppe aus `dlMu.requestedUserIds` (Gruppierungsmodus `FIXED`)
  oder die korrelationsbasierte Auswahl aus Abschnitt 5.16.
- `MU_ADAPTIVE`: adaptive Teilgruppe der bereiten Nutzer (unten); verlangt
  `IDEAL_CSI` und ZF oder RZF.

**Kandidaten.** MU wird nur versucht, wenn die erlaubte Kanalbreite 20, 40, 80
oder 160 MHz beträgt und der PHY-Betriebsbreite entspricht. Das Kopf-MPDU der
EDCA-Warteschlange muss QoS-Daten tragen; seine TID gilt für alle Nutzer. Eine
gebundene Station ist Kandidat, wenn sie assoziiert ist, eine
BlockAck-Vereinbarung für diese TID besitzt, HE unterstützt und ein sendbares
MPDU hat. Auf RUs mit mehr als 242 Tönen ist eine Station zusätzlich nur
Kandidat, wenn AP und Station LDPC unterstützen; sonst lautet ihre Eignung
`bcc_ru_not_allowed`, und bleiben deshalb weniger als zwei Kandidaten, lehnt der
Scheduler die Gruppe mit demselben Ergebnis ab. Mit weniger als zwei Kandidaten
oder bei abgelehnter Gruppe sendet der AP SU.

Der HE-MU-TxVector verwendet die Vollband-RU (242, 484, 996 oder 2×996 Töne),
NSS eins je Nutzer, das Guard-Intervall aus `HeConfiguration` und die
Codierung

\[
  \mathrm{LDPC}(\mathcal G) = \mathrm{LDPC}_\mathrm{AP} \wedge
    \bigwedge_{u\in\mathcal G} \mathrm{LDPC}_u,\qquad
  m_\mathrm{max}(\mathcal G) =
  \begin{cases} 11 & \text{LDPC} \\ 9 & \text{BCC,}\end{cases}
\]

dieselbe Regel wie `WifiRemoteStationManager::UseLdpcForDestination` für SU.
802.11ax erlaubt BCC nur bis HE-MCS 9 und auf RUs bis 242 Töne. Liefert der
RemoteStationManager für eine BCC-Gruppe einen MCS über 9, wird die Gruppe als
`invalid_rate` abgelehnt.

**Ratenquelle.** Mit `STATION_MANAGER` übernimmt jeder Nutzer den MCS, den der
RemoteStationManager (zum Beispiel Minstrel) für eine SU-Übertragung an ihn
wählen würde. Mit `IDEAL_CSI` wählt der Scheduler den MCS aus der
Kanalabstraktion: Für den CSI-Zeitpunkt $t_\mathrm{csi}$ (Abschnitt 5.16)
werden der ZF- oder RZF-Precoder der Gruppe und die Ton-SINRs
$\gamma_u[k]$ auf den Datentönen der RU berechnet. Die Referenz-SNR je Nutzer
ist

\[
  \rho_u = \frac{P_\mathrm{RU}\,G_{\mathrm{rx},u}\,10^{-L_u/10}}
                {kTB\,10^{NF/10}}
\]

mit der über die RU-Töne integrierten AP-Sendeleistung $P_\mathrm{RU}$, dem
Empfangsgewinn $G_{\mathrm{rx},u}$ der Station, dem Wideband-Verlust $L_u$,
$T=290\,\mathrm{K}$ und der Kanalbreite $B$. Für jeden MCS
$m\in\{0,\ldots,11\}$ liefert die gewählte Abbildung (Abschnitt 5.20 oder 5.6)
$\gamma_{\mathrm{eff},u}(m)$. Diese Tabellen werden nur bei exakt
unverändertem Kanal, Verlust, Frequenzraster, Empfangsgewinn und
Sendeleistung wiederverwendet.

**Bewertung.** Die Bewertung $S$ und die MCS-Suche sind als freie Funktionen
`SionnaRateScore` und `SionnaSearchMcs` im Schedulerheader verfügbar, damit
andere Ratenwahlen dieselbe Zielfunktion verwenden. Für eine Gruppe
$\mathcal G$ mit MCS-Vektor $\mathbf m$ und
geplanten PSDU-Größen $L_u$ in Byte lautet die Bewertung

\[
  S(\mathcal G,\mathbf m) =
  \frac{\sum_{u\in\mathcal G} L_u\bigl(1-\mathrm{PER}_u(m_u,L_u)\bigr)}
       {\max_{u} T_\mathrm{PPDU}(L_u,m_u) + T_\mathrm{Ack} + T_\mathrm{Schutz}}.
\]

$\mathrm{PER}_u$ stammt aus dem ErrorRateModel der Station;
$T_\mathrm{Ack}$ und $T_\mathrm{Schutz}$ sind die nativen ns-3-Zeiten für
Bestätigung und Schutz. Es gilt $S=0$, wenn ein MCS nicht unterstützt wird, ein
MPDU nicht hinzugefügt werden kann oder die PPDU-Höchstdauer oder die
verbleibende TXOP überschritten wird. Vor der Aggregation wird $L_u$ aus der
Warteschlange, der A-MPDU-Grenze und der PPDU-Höchstdauer geschätzt. Die
MCS-Suche beginnt je Nutzer beim höchsten unterstützten MCS mit positiver
effektiver SINR und führt zwei Koordinatendurchläufe über MCS
$0,\ldots,m_\mathrm{max}(\mathcal G)$ aus. Nach der
nativen Aggregation wird einmal mit den tatsächlichen PSDU-Größen
nachoptimiert; der verfeinerte TxVector wird nur übernommen, wenn alle MPDUs
die nativen Grenzen weiter einhalten.

**Adaptive Gruppierung.** Die bereiten Nutzer werden nach ihrer letzten
Bedienung sortiert, älteste zuerst. Ausgehend von allen Kandidaten wird die
Gruppe bewertet; danach wird der Nutzer mit der kleinsten effektiven SINR bei
MCS 0 entfernt, ausgenommen der am längsten nicht bediente Nutzer. Das
wiederholt sich bis zu zwei Nutzern; rangdefiziente Gruppen werden
übersprungen. Gewählt wird die Gruppe mit dem größten $S$. Die konfigurierte
Nutzerliste ist nur die Obergrenze der Gruppengröße. Dies ist eine begrenzte
Heuristik, keine optimale Gruppensuche.

**Installation zum Sendezeitpunkt.** Bei `PhyTxPsduBegin` einer HE-MU-PPDU
wählt der Scheduler den Precoder für die tatsächlich gesendeten Nutzer erneut
aus dem CSI-Snapshot zum Zeitpunkt $t_\mathrm{csi}$ und installiert ihn
zusammen mit dem getrennten Übertragungssnapshot zum Zeitpunkt
$t_\mathrm{tx}$ im Adapter. Bei einer HE-SU-PPDU an eine gebundene Station
installiert er den Übertragungssnapshot zum Zeitpunkt $t_\mathrm{tx}$ und, als
Precoder dieses AP, MRT aus dem CSI-Snapshot zum Zeitpunkt $t_\mathrm{csi}$
wie bei MU. Der Empfang wird auf dem Übertragungskanal bewertet. Für den
Kanal $h(t)=[1, e^{j2\pi f t}]$ und eine Verzögerung $d=t_\mathrm{tx}-t_\mathrm{csi}$
ergibt das die SINR

\[
  \gamma = \frac{\lvert h(t_\mathrm{tx})\,h(t_\mathrm{csi})^H\rvert^2}
                {\lVert h(t_\mathrm{csi})\rVert^2}\,\rho
          = 2\cos^2(\pi f d)\,\rho
\]

statt $2\rho$ bei aktueller CSI.

**Ratenlernen.** Mit `IDEAL_CSI` schließt `ns-3.40-external-mu-rate.patch`
die Rückmeldungen von MU-Daten pro Station aus der Minstrel-Statistik aus; die
nächste SU-Datenübertragung an die Station aktiviert das Lernen wieder.
BlockAck- und Retry-Buchführung bleiben unverändert.

Der optionale Diagnoserückruf meldet jede Schedulerentscheidung mit Ergebnis,
Nutzerstatus und Warteschlangenstand. Er meldet Entscheidungen, nicht
tatsächlich gesendete PPDUs.

### 5.23 Integrationspatches für ns-3.40

`CMakeLists.txt` des Moduls prüft beim Konfigurieren sechs Patches gegen den
ns-3-Baum und wendet fehlende vorwärts an. Sie halten die Kernänderungen klein:

| Patch | Änderung | Zweck |
| --- | --- | --- |
| `ns-3.40-he-calibration-context.patch` | `ErrorRateModel::GetPayloadChunkSuccessRate` mit PPDU und Chunkanteil, aufgerufen aus `InterferenceHelper` | kontextabhängige Nutzdatenmodelle (BER-Wrapper, kalibrierter Pilot); bestehende Fehlermodelle unverändert |
| `ns-3.40-mimo-stream-limits.patch` | HT-Entität und HT-Capabilities auf vier Streams begrenzt; Stream-Capability-Abfrage nutzt HE-NSS bis acht; VHT-MCS 9 bei 20 MHz für NSS 6 zulässig | PHYs mit mehr als vier Streams |
| `ns-3.40-external-mu-rate.patch` | `MinstrelHtWifiManager::SetExternalDataRate` | extern gewählte MU-Raten aus dem SU-Lernen ausschließen |
| `ns-3.40-minstrel-he-mcs-list.patch` | Minstrel-Initialisierung verwendet die lokale HE-MCS-Liste | STA-MCS-Grenze 9 ohne Zugriff auf zwölf vorausgesetzte Einträge |
| `ns-3.40-he-sig-coding.patch` | `HePpdu` führt ein Codierungsfeld im HE-SU- und HE-MU-SIG-Header und setzt LDPC beim Rekonstruieren des TxVectors | ohne Patch verwirft `WifiPhy::Send` mit `ResetTxVector()` die Codierung; jeder HE-Empfänger dekodiert dann BCC, auch bei LDPC-Sendung |
| `ns-3.40-bsrp-qos-null.patch` | eine Station ohne Uplink-BA-Vereinbarung beantwortet einen BSRP-Trigger mit einem QoS-Null (TID 0, No Ack); sonst unverändert | Sounding-Sendezeit (Abschnitt 5.26): ohne Patch antwortet sie nicht, und der Trigger belegt das Medium nicht |

### 5.24 Ideale SU-Ratenwahl

`SionnaIdealRateWifiManager` (`model/sionna-ideal-rate-wifi-manager.{h,cc}`,
TypeId `ns3::SionnaIdealRateWifiManager`) ist ein `WifiRemoteStationManager`
für den AP. Für jeden Datenrahmen an eine Station bewertet er alle zulässigen
Paare aus Streamzahl $n\in\{1,\ldots,n_\mathrm{max}\}$ und MCS
$m\in\{0,\ldots,m_\mathrm{max}\}$ auf der aktuellen CSI mit derselben
Bewertung $S$ wie der MU-Scheduler (Abschnitt 5.22) für einen Nutzer:

\[
  S(n,m) = \frac{L\,\bigl(1-\mathrm{PER}(n,m,L)\bigr)}
                {T_\mathrm{PPDU}(L,n,m) + T_\mathrm{O}},\qquad
  (n^\ast, m^\ast) = \arg\max_{n,m} S(n,m).
\]

Dabei ist $n_\mathrm{max}$ das Minimum aus AP-Sendestreams,
Stationsstreams und Empfangsstreams, $m_\mathrm{max}=11$ mit LDPC und 9 mit
BCC, $L$ das Attribut `PsduBytes` (Standard 1500) und $T_\mathrm{O}$ das
Attribut `Overhead` (Standard 0). PER stammt aus `CalculateMimoRx` des
Adapters mit dem Precoder $W_n$ der Laufzeit (SVD, MRT oder offene Schleife)
und der Empfangsleistung

\[
  P = \int \Phi_\mathrm{tx}(f)\,\mathrm{d}f \cdot 10^{-L_\mathrm{wb}/10}\cdot G_\mathrm{rx},
\]

dem Integral der HE-Sende-PSD des AP nach Wideband-Verlust und Empfangsgewinn;
das sind dieselben Eingaben wie im HE-SU-Pfad des Adapters. Bei Gleichstand
gewinnt die kleinere Streamzahl, dann der kleinere MCS. Solange CFR, Leistung,
Breite, Guard-Intervall, Codierung und Streamgrenze unverändert sind, wird die
Wahl wiederverwendet. Ein unbekanntes Ziel oder eine schmalere
Sendegelegenheit als das CFR-Raster erhält HE-MCS 0 mit einem Stream.
Steuerrahmen verwenden `ControlMode`; die Tracequelle `Rate` meldet jede neue
Wahl.

`Configure(adapter, links, precoder)` verbindet den Manager nach der
Geräteinstallation mit dem Adapter, einer Linkquelle
(`SionnaIdealRateLink`: CFR auf dem Senderaster, Wideband-Verlust,
Empfänger-PHY) und dem Precoder. `SvdPrecoder`, `MrtPrecoder` und
`OpenLoopPrecoder` bilden die Precoder der Beispiele nach; `Evaluate` und
`Best` sind die statische Bewertung für Tests und Offline-Vergleiche.

Die Performanzbeispiele wählen den Manager mit `rateAdaptation=ideal`. Die
Runner setzen mit `RATE_CONTROL` beide Pfade gemeinsam: `ideal` verwendet den
Manager für SU und `IDEAL_CSI` für MU, `minstrel` verwendet Minstrel für SU und
`STATION_MANAGER` mit fester Gruppe für MU. Ohne `RATE_CONTROL` gelten die
bisherigen Einzeloptionen. Der SU-Fallback des MU-Schedulers sendet mit dem
RemoteStationManager des AP und damit mit derselben Klasse wie SU. Die
Stationen behalten Minstrel für ihre Uplinkrahmen.

### 5.25 Komprimierte MU-Rückmeldung (Unterphase 6.6)

Mit `DlMuMimoFeedbackRepresentation::QUANTIZED_CHANNEL` gruppiert und präcodiert
der AP nicht mit der wahren CSI-Zeit-CFR $h_u[k]\in\mathbb C^{1\times N_\mathrm{tx}}$,
sondern mit seiner Schätzung $\hat h_u[k]$ aus der HE-MU-Rückmeldung jeder
Station (`EstimateFromCompressedFeedback`, `DlMuMimoRuntime::ApplyFeedback`).
Position $p$ der CFR ist Ton $p-N_\mathrm{sc}/2$. Das Sionna-Gitter ist dreimal
so breit wie die HE-FFT (768 Töne bei 20 MHz); die Feedbacktöne liegen in seiner
Mitte. Ihre Kanalbreite (`feedbackChannelWidthMhz`) setzt der Scheduler aus der
AP-PHY, sie wird nicht aus der Gittergröße geschlossen.

**Feedbacktöne.** Für die Vollband-RU meldet die Station auf den Tönen
$\mathcal T(B,N_g)$:

| $B$ | $N_g=4$ | $N_g=16$ | $N_s$ |
|---|---|---|---|
| 20 MHz | $-122$, $-120{:}4{:}-4$, $-2$ und gespiegelt | $-122$, $-116{:}16{:}-4$, $-2$ und gespiegelt | 64 / 20 |
| 40 MHz | $-244{:}4{:}-4$ und gespiegelt | $-244{:}16{:}-4$ und gespiegelt | 122 / 32 |
| 80 MHz | $-500{:}4{:}-4$ und gespiegelt | $-500{:}16{:}-4$ und gespiegelt | 250 / 64 |

Die Liste ist aus der Erinnerung an das Muster der IEEE-802.11ax-Tabelle
geschrieben und **noch nicht gegen die Tabelle des Standards geprüft**; dieselbe
Quelle erzeugt `data/he_feedback_tones.json`. $N_g=1$ meldet jede Position und
dient nur als Referenz.

**Richtung.** Auf jedem Feedbackton $t$ ist
$v_u[t]=h_u^H[t]/\lVert h_u[t]\rVert$. Die Givens-Zerlegung aus Abschnitt 5.12
liefert $N_a=2(N_\mathrm{tx}-1)$ Winkel, quantisiert mit
$(b_\phi,b_\psi)\in\{(7,5),(9,7)\}$; rekonstruiert wird $\hat v_u[t]$.

**Betrag.** Mit $\bar P_u=\frac1{N_s}\sum_t\lVert h_u[t]\rVert^2$ meldet die
Station das Delta-SNR

\[
  \hat\Delta_u[t]=\operatorname{clip}_{[-8,7]}
  \operatorname{round}\Bigl(10\log_{10}\frac{\lVert h_u[t]\rVert^2}{\bar P_u}\Bigr)
  \ \mathrm{dB},\qquad
  \hat P_u[t]=c_u\bar P_u\,10^{\hat\Delta_u[t]/10},
\]

wobei $c_u$ den Mittelwert von $\hat P_u$ über die Feedbacktöne auf
$\bar P_u$ setzt. Die mittlere SNR (8 Bit) nutzt der AP exakt; der
Widebandverlust des Snapshots bleibt unverändert (vereinfachende Annahme,
im Code als `shortcut` markiert). Ohne Quantisierung wird $\hat P_u[t]=\lVert h_u[t]\rVert^2$.

**Schätzung.** $\hat h_u[t]=\sqrt{\hat P_u[t]}\,\hat v_u^H[t]$; jeder Ton $k$
übernimmt den Wert des nächstgelegenen Feedbacktons (bei Gleichstand des
niedrigeren). Ohne Quantisierung und mit $N_g=1$ gilt
$\hat h_u[k]=h_u[k]$.

**Verwendung.** Korrelationsgruppierung und ZF/RZF/MMSE verwenden
$\hat H$; der gespeicherte Snapshot bleibt die wahre CSI-Zeit-CFR, und die
PHY wertet die SINR auf dem Übertragungskanal zum Zeitpunkt $t_\mathrm{tx}$
aus. Die `IDEAL_CSI`-Ratenwahl bewertet Precoder und SINR auf $\hat H$: Der AP
sieht die verbleibende Inter-User-Interferenz nicht und kann die Rate
überschätzen, mit grober Rückmeldung auch unterschätzen (Live-Lauf,
Protokoll 7.29: $-86$ % Goodput). Der SU-Fallback bildet MRT aus der Schätzung
mit dem SU-Codebook gleicher Auflösung ($(7,5)\to(4,2)$, $(9,7)\to(6,4)$) und
gleichem $N_g$. Die Diagnosespalten `FirstBin*` liegen im Sionna-Gitter im
Schutzband und zeigen dort mit quantisierter Rückmeldung nicht die IUI im Kanal.

**Berichtsgröße** je Station mit einem Stream
(`GetHeMuFeedbackReportBits`, für Unterphase 6.7):

\[
  N_\mathrm{bit}=N_s\bigl((N_\mathrm{tx}-1)(b_\phi+b_\psi)+4\bigr)+8,
\]

etwa 1048 Bit für 20 MHz, $N_g=16$, vier Sendeantennen und $(9,7)$.

**Konfiguration.** `DlMuMimoRuntimeConfiguration::feedbackCodebook`
(`MU_COARSE`, `MU_FINE`, `UNQUANTIZED`) und `feedbackNg` (4, 16; 1 als
Referenz) gelten nur mit `QUANTIZED_CHANNEL`. Abgelehnt werden SU-Codebooks,
andere $N_g$, ein fester Precoder und ($N_g$ 4/16) Kanalbreiten außer
20/40/80 MHz. Der MU-Monolith wählt die Rückmeldung mit
`muFeedback=perfect|coarse|fine` und `feedbackNg=4|16`; Läufe mit einer
Station behalten ihre perfekte MRT. Die Sendezeit des Soundings und das
CSI-Alter beschreibt Abschnitt 5.26.

### 5.26 Sounding-Sendezeit und CSI-Alter (Unterphase 6.7)

Mit `DlMuMimoRuntimeConfiguration::soundingInterval` $T_s>0$ sondiert der
`SionnaDlMuMimoScheduler` alle gebundenen MU-Stationen zu den Zeitpunkten
$kT_s$ ab $t=0$, jeweils beim ersten Kanalzugriff danach. Verpasste Zeitpunkte
fallen zu einem Sounding zusammen. $T_s=0$ (Default) ändert nichts.

**Dauer.** `GetHeSoundingDuration` setzt eine Sequenz für $U$ Stationen und
$N_\mathrm{tx}$ AP-Antennen aus ns-3-Dauern zusammen:

\[
  T_\mathrm{sound}=T_\mathrm{NDPA}+T_\mathrm{NDP}+T_\mathrm{BFRP}+T_\mathrm{report}+3\,\mathrm{SIFS}.
\]

| Teil | Modell |
|---|---|
| NDPA | Non-HT 6 Mbit/s, $21+4U$ Oktette |
| NDP | HE-SU-Präambel mit HE-LTFs für $N_\mathrm{tx}$ Streams (2x HE-LTF, 1,6 µs GI), ohne Daten |
| BFRP-Trigger | Non-HT 6 Mbit/s, $28+6U$ Oktette |
| Berichte | eine HE-TB-PPDU, gleiche RUs (größter RU-Typ mit mindestens $U$ RUs), `soundingReportMcs` (Default 3), je Station S-MPDU mit Action-No-Ack-Rahmen (35 Oktette) und $\lceil N_\mathrm{bit}/8\rceil$ Oktetten (Abschnitt 5.25) |

Mit perfekter Rückmeldung zählt der Bericht wie $(9,7)$ mit `feedbackNg`.
Packet Extension wird nicht modelliert. Beispiel: 20 MHz, zwei Stationen, vier
Antennen, $N_g=16$, MCS 3: $T_\mathrm{sound}=408{,}8$ µs. Ein unabhängiges
Python-Skript (`tools/generate_sounding_reference.py`) prüft neun Fälle.

**Abbildung in ns-3.40.** ns-3.40 kennt weder NDPA noch NDP. Der Scheduler
sendet deshalb als `UL_MU_TX` einen BSRP-Trigger an alle Stationen, die mit
einer HE-TB-PPDU antworten. Die UL-Länge streckt die TB-PPDU über NDPA, NDP und
zwei SIFS; das Padding des Triggers gleicht die Symbolrundung der TB-PPDU aus.
Trigger, SIFS und TB-PPDU belegen so $T_\mathrm{sound}$ auf etwa 2 µs genau. Eine
Station ohne Uplink-BA-Vereinbarung antwortet in ns-3.40 nicht auf BSRP; der
Kernpatch `ns-3.40-bsrp-qos-null.patch` (Abschnitt 5.23) lässt sie ein QoS-Null
senden. Sondiert wird erst, wenn alle gebundenen Stationen assoziiert sind und
die volle Kanalbreite frei ist.

**CSI.** Bei Sequenzbeginn $t_s$ (Kanalzugriff) speichert der Scheduler den
Snapshot des Providers. Ab dem Sequenzende verwenden MU-PPDUs und der
SU-Fallback (MRT) diese CSI; vor dem ersten Sounding gilt die aktuelle CSI.
Das CSI-Alter einer PPDU ist $t_\mathrm{tx}-t_s\geq0$. Abkürzung: Die Messung
zählt zum Sequenzbeginn statt zum NDP, der real etwa 100 µs später liegt.
`MimoCsiTimingConfiguration::csiTimeSource` ersetzt dazu das feste Raster;
`updateInterval` und `feedbackDelay` müssen 0 sein.

**Fehler.** Überschreitet die gestreckte TB-PPDU die HE-TB-Höchstdauer
(L-SIG-Länge 4095, etwa 5,5 ms), lehnt die Konfiguration ab und nennt
`soundingReportMcs`. Passt eine Sequenz nicht in eine ganze TXOP, bricht die
Simulation beim Versuch mit einem Hinweis auf das TXOP-Limit ab; in einer
fortgesetzten TXOP versucht der Scheduler es beim nächsten Zugriff erneut.

**Traces und Monolith.** Trace-Quellen `Sounding` (Beginn, Dauer, Stationen)
und `MuCsi` (CSI-Zeitstempel je HE-MU-PPDU). Der MU-Monolith hat
`soundingIntervalMs` (0 = aus), `soundingReportMcs` (3) und `soundingTrace`.
Nur `soundingTrace` schreibt `sounding_results.csv` und hängt `CsiAge_us` an
`mu_rx_results.csv` an; es schaltet `mimoTrace` ein. Läufe mit einer Station
lehnen Sounding ab.

Nicht modelliert: Sounding eines Teils der Gruppe, eine Bericht-MCS je Station,
Fehler im NDP oder Bericht, verlorene Berichte.

### 5.27 Mehrantennen-Stationen im Downlink-MU (Unterphase 6.9)

Alle Stationen eines Laufs haben dasselbe RX-Array mit $N_r$ Antennen, der AP
hat $N_\mathrm{tx}$ Antennen. Der reziproke Stern (Abschnitt 5.21)
kanonisiert jeden AP/STA-Kanal auf AP→STA; Sionna RT verfolgt ihn mit
`scene.tx_array` am AP und `scene.rx_array` an der Station. $N_\mathrm{tx}$ und
$N_r$ dürfen deshalb verschieden sein, ohne Änderung am Server oder an der
IPC. Unterschiedliche Antennenzahlen zwischen Stationen sind nicht möglich
(Abschnitt 8).

**Streams.** Jeder Nutzer erhält einen Stream je Antenne, $n_u=N_r$. Mit $U$
Nutzern gilt

\[
  S=\sum_u n_u=U N_r\leq N_\mathrm{tx}\leq 8,\qquad 1\leq N_r\leq 4 .
\]

Die Grenze $N_r\leq4$ ist die 802.11ax-Grenze von vier Streams je MU-Nutzer.
Der Helper lehnt andere Kombinationen ab und verlangt `maxNss` $=N_r$.

**Precoder.** ZF, RZF und MMSE (Abschnitt 5.14) stapeln die Zeilen aller
Empfangsantennen aller Nutzer:

\[
  \bar H[k]=\begin{bmatrix}H_{u_0}[k]\\ \vdots\\ H_{u_{U-1}}[k]\end{bmatrix}
  \in\mathbb C^{S\times N_\mathrm{tx}},\qquad H_u[k]\in\mathbb C^{N_r\times N_\mathrm{tx}} .
\]

Die Formeln bleiben, mit $S$ statt $U$: $\Vert W[k]\Vert_F^2=S$, also gleiche
Leistung je Stream, und für MMSE

\[
  \widetilde W_\mathrm{MMSE}[k]
    =\bar H_\rho^H[k]\left(\bar H_\rho[k]\bar H_\rho^H[k]+S I\right)^{-1},
  \qquad \bar H_\rho[k]=\mathrm{diag}\bigl(\sqrt{\rho_u}\,\mathbf 1_{N_r}\bigr)\bar H[k].
\]

Die Spalten folgen der Nutzer-ID und darin der Empfangsantenne; Spalte $(u,r)$
trägt den lokalen Stream $r$ von Nutzer $u$. Mit $N_r=1$ ist $S=U$ und die
Rechnung identisch zur bisherigen.

Der Plan sah zusätzlich einen Empfangskombinierer $G_u[k]$ aus den ersten $n_u$
linken Singulärvektoren von $H_u[k]$ vor. Mit $n_u=N_r$ ist $G_u$ unitär. Für
$D=\mathrm{blockdiag}(G_u^H)$ gilt bei ZF, RZF und MMSE gleichermaßen

\[
  \bar H^H D^H\left(D\bar H\bar H^H D^H+\alpha I\right)^{-1}
  =\bar H^H\left(\bar H\bar H^H+\alpha I\right)^{-1}D^H ,
\]

der Precoder dreht also nur die Streams jedes Nutzers unitär, bei gleicher
Norm. SINR je Stream und Rate sind gleich; der Kombinierer entfällt deshalb.
ZF trennt auch die Streams eines Nutzers voneinander. Ein Nutzer gewinnt
dadurch keinen SVD-Gewinn unter seinen eigenen Streams; Blockdiagonalisierung
ist nicht modelliert.

**Empfänger.** `DlMuMimoLinkModel` detektiert unverändert mit LMMSE über die
$N_r$ Antennen des Nutzers; die Streams der anderen Nutzer gehen in die
Störkovarianz ein, die SNR je Stream ist $\rho_u/\Vert W[k]\Vert_F^2$.
Beispiel (Test `DlMuMimoZfRzfAnalyticalTest`): zwei Nutzer mit je zwei
Antennen an vier AP-Antennen, $\bar H=I+cE_{02}$ mit $|c|=1$. Dann ist
$\bar H^{-1}=I-cE_{02}$ und ZF liefert für jeden Stream
$\mathrm{SINR}=\rho/\Vert\bar H^{-1}\Vert_F^2=\rho/5$ ohne
Inter-User-Interferenz.

**Scheduler und Ratenwahl.** `SionnaDlMuMimoScheduler` setzt im TxVector je
Nutzer $N_\mathrm{SS}=N_r$ (Antennenzahl der Stations-PHY). Die
`IDEAL_CSI`-Ratenwahl bildet die effektive SINR eines Nutzers über alle Töne
und alle seiner Streams. Der SU-Fallback verwendet bei $N_r>1$ SVD mit dem NSS
der PPDU, bei $N_r=1$ wie bisher MRT. Der Helper gibt der AP-PHY $U N_r$
Streams, der Stations-PHY $N_r$.

**Rückkanal.** Eine Station mit $N_r>1$ sendet ihre HE-SU-PPDUs ohne
Precoding: Stream $s$ auf Port $s$, die übrigen Ports schweigen. Minstrel wählt
$N_\mathrm{SS}\leq N_r$. Der Adapter verwendet dazu die ersten
$N_\mathrm{SS}$ Spalten von $H_\mathrm{UL}[k]=H_\mathrm{DL}[k]^T$, die
Sendeleistung teilt sich auf $N_\mathrm{SS}$ Streams auf.

**Grenzen.** Komprimierte MU-Rückmeldung (Abschnitt 5.25) und Sounding
(Abschnitt 5.26) beschreiben eine Empfangsantenne ($N_c=1$); der Helper lehnt
beide bei $N_r>1$ ab. Die Korrelationsmetrik der adaptiven Gruppierung liest
nur die erste Empfangsantenne jedes Nutzers. ns-3.40 bemisst die Zahl der
HE-LTFs einer MU-PPDU nach dem größten NSS eines Nutzers statt nach $S$; das
betrifft nur die Präambeldauer und galt schon vorher.

**Monolith.** `staAntennaCount` (1–8 mit einer Station, 1–4 bei MU) setzt
$N_r$ als $1\times N_r$-Zeile; `streams` muss gleich sein. Bei MU gilt
`antennaCount` $\geq$ `sim_max_stas`$\cdot N_r$. Mit einer Station ist
`streams` die NSS-Obergrenze der Ratenwahl, präkodiert wird mit SVD. Der
Runner bietet `--test_scenario=2` (vier AP-Antennen, zwei Stationen mit je
zwei Antennen), der Watchdog die Liste `STA_ANTENNAS` und Laufnamen
`..._<n>STA<N_r>_...`.

## 6. High-Level-API

### 6.1 Typen, Besitz und Defaults

SionnaMimoHelper ist ein wertbasierter, simulationsunabhängiger
Konfigurationshalter. Sein Konstruktor erzeugt einen gültigen SISO-Vertrag;
der Konstruktor mit SionnaMimoConfiguration und SetConfiguration prüfen eine
vollständige Kopie, bevor sie den gespeicherten Zustand ersetzen. Eine
fehlgeschlagene Änderung lässt den bisherigen Zustand damit unverändert. Alle
Validierungsfehler sind std::invalid_argument mit einem SionnaMimoHelper-
Präfix und benötigen weder Simulator, Node noch eine ZMQ-Verbindung.

SionnaMimoArrayConfiguration enthält Zeilen, Spalten, vertikalen und
horizontalen Abstand in Wellenlängen, Elementmuster und Polarisation. Die
repräsentierten Sionna-Muster sind isotrop, dipole, half-wave dipole und
TR 38.901. Vertikale und horizontale Polarisation erzeugen je Element einen,
duale Polarisation zwei Antennenports. Für Zeilenzahl \(R\), Spaltenzahl \(C\)
und Polarisationsfaktor \(p\in\{1,2\}\) gilt deshalb

\[
  N_\mathrm{array} = R C p.
\]

SionnaMimoOrientation speichert Azimut, Elevation und Rollwinkel in Grad. Die
SionnaMimoConfiguration führt beide Arrays, den Modus, TX-/RX-Antennenzahl,
maximale NSS, Empfänger, Normalisierung, Empfängerrauschzahl,
Effective-SINR-Modell, explizite EESM-Betas und eine Map von ns-3-Node-ID auf
Orientierung sowie optional MimoPrecodingMatrix oder eine explizite
SionnaMimoBeamformingConfiguration zusammen. Die
festgeschriebenen Defaults sind:

- Modus SISO, eine TX-Antenne, eine RX-Antenne und maximale NSS eins;
- TX-Array 1 x 1, Abstände 0,5 Wellenlängen, TR-38.901-Muster, vertikale
  Polarisation;
- RX-Array 1 x 1, Abstände 0,5 Wellenlängen, Dipolmuster, vertikale
  Polarisation;
- keine explizite knotenspezifische Orientierung; der API-Lesezugriff liefert
  dafür neutrale Nullwinkel, während Apply kein IPC-Feld erzeugt und der
  Server deshalb für alte und neue 1x1-Aufrufe exakt seine bisherige interne
  Orientierung [0, -180, 0] beibehält;
- linearer MMSE-Empfänger und gemeinsame Unit-Average-Power-Normalisierung
  über alle Subcarrier und Antennenpaare gemäß Abschnitt 4.3;
- 7 dB Empfängerrauschzahl entsprechend dem ns-3.40-WifiPhy-Default;
- MEAN_UNCODED_BER als HE-Effective-SINR-Modell ohne Mappingparameter;
  EESM ist explizit wählbar, ohne implizite MCS-Betas;
- weder ein fester Precoder noch Beamformingoptionen oder eine ausgewählte
  Precodingmomentaufnahme. Die Kanal-/Detektorpfade bleiben erhalten; die anschließende
  BER-Abbildung ist nun der allgemeine Default.

SetNodeOrientation, ClearNodeOrientation und GetNodeOrientation verwalten die
knotenbezogenen Winkel. SetEesmBeta, HasEesmBeta und GetEesmBeta verwalten
explizite lineare Betas für HE MCS 0 bis 11. SetPrecodingMatrix,
ClearPrecodingMatrix, HasPrecodingMatrix und GetPrecodingMatrix verwalten den
optionalen festen Precoder atomar. Die gespeicherte Konfiguration bleibt ein
wertbasierter Vertrag und verändert Simulationsobjekte erst mit Apply.

### 6.2 Unterstützte Betriebsarten

GetSupportedModes und IsModeSupported melden vier akzeptierte Modi:

1. SISO mit genau einer TX- und einer RX-Antenne sowie NSS eins;
2. SU_MIMO_SPATIAL_MULTIPLEXING mit linearem MMSE-Empfänger. Ohne W[k]
   bleibt genau ein Stream je TX-Antenne aktiv; mit explizitem festem W[k]
   bestimmt dessen Spaltenzahl \(N_s\);
3. SU_BEAMFORMING mit explizit gewähltem MRT oder SVD. SelectPrecoding erzeugt
   aus der übergebenen CSI-Matrix genau eine unveränderliche Auswahl, die
   Apply anschließend über den vorhandenen festen-W[k]-Pfad installiert.
4. MU_MIMO für den Helper-installierten HE-Downlink mit einem Stream und einer
   Empfangsantenne je Station, der Vollband-RU (242, 484, 996 oder 2×996
   Töne bei 20, 40, 80 oder 160 MHz) und expliziter Laufzeitkonfiguration
   (Abschnitte 5.22 und 6.8).

Festes benutzergegebenes Precoding bleibt bewusst
SU_MIMO_SPATIAL_MULTIPLEXING zugeordnet, weil es keine aus H[k] abgeleitete
Strahlformung implementiert. MRT ist weiterhin auf perfektes aktuelles
2x1-MISO-CSI und einen Stream begrenzt. SVD unterstützt Gleichleistung,
quantisiertes HE-/EHT-SU-Feedback und explizites CSI-Alter. Räumliche
Wasserfüllung ist mit unquantisiertem aktuellem CSI verfügbar; ihre
Kombination mit Feedbackquantisierung oder Alterung bleibt aufgrund des
semi-unitären Feedbackvertrags unzulässig. MU_MIMO wird nur ohne explizite `dlMu`-Konfiguration oder außerhalb von
`InstallDownlink` eindeutig abgelehnt. Ebenso werden der
repräsentierte Zero-Forcing-Empfänger, eine unnormalisierte CFR und Mutual
Information als PER-wirksames Effective-SINR-Modell abgelehnt. Die
MI-Kompression aus Abschnitt 5.4 bleibt eine Diagnosemetrik.

### 6.3 Zentrale Konsistenzprüfung

Validate erzwingt gemeinsam die Grenzen von Sionna, ns-3-Wi-Fi und dem
Phase-1-Abstraktionsmodell:

- Arraydimensionen und Abstände sind endlich und positiv; die abgeleitete
  Portzahl stimmt exakt mit numTxAntennas beziehungsweise numRxAntennas
  überein;
- TX-/RX-Antennenzahlen und maxNss liegen im ns-3.40-Bereich 1 bis 8;
- SISO besitzt exakt die Dimensionen 1 x 1 und maxNss eins;
- SU-MIMO ohne W[k] erfüllt weiterhin
  \(2\leq N_\mathrm{tx}\leq N_\mathrm{rx}\leq8\) und
  \(N_\mathrm{ss,max}=N_\mathrm{tx}\);
- SU-MIMO mit W[k] erfüllt
  \(1\leq N_s=N_\mathrm{ss,max}\leq
  \min(N_\mathrm{tx},N_\mathrm{rx})\). TX- und Streamdimension stimmen
  exakt mit der Matrix überein; Subcarrierzahl, Koeffizienten und
  Leistungsnorm sind bereits Bestandteil des unveränderlichen
  MimoPrecodingMatrix-Vertrags;
- SU_BEAMFORMING besitzt mindestens zwei TX-Antennen, kein gleichzeitig
  benutzergegebenes W[k] und eine explizite MRT- oder SVD-Konfiguration;
- MRT verlangt genau eine RX-Antenne, einen Stream, unquantisiertes aktuelles
  CSI und unveränderte SVD-Standardoptionen;
- SVD prüft endliche positive Referenz-SNR und Rauschleistung, einen relativen
  Rangschwellwert in (0,1), HE/EHT und unquantisiertes, grobes oder feines
  SU-Codebook sowie nichtnegative CSI-Zeiten. Wasserfüllung schließt
  Quantisierung und positives CSI-Alter aus;
- jede Änderung der Konfiguration oder einer Knotenorientierung verwirft eine
  zuvor ausgewählte Momentaufnahme, damit Apply kein veraltetes W[k] nutzt;
- Azimut und Rollwinkel liegen endlich in [-180, 180] Grad, Elevation endlich
  in [-90, 90] Grad;
- die Rauschzahl ist endlich und nicht negativ;
- jedes vorhandene EESM-Beta gehört zu HE MCS 0 bis 11 und ist endlich und
  positiv.

ValidateForHeMcs ergänzt die nutzungsbezogene Vollständigkeitsprüfung: Der MCS
muss in 0 bis 11 liegen, und bei `effectiveSinrModel = EESM` muss das konkret
verwendete MCS ein explizites Beta besitzen, unabhängig vom Modus. Die
Defaultabbildung MEAN_UNCODED_BER benötigt kein Beta. Damit werden keine
unbelegten Kalibrierwerte eingeführt.

### 6.4 Gemeinsamer Integrationsaufruf

Apply erhält einen vorhandenen SionnaHelper, getrennte
SpectrumWifiPhyHelper-Instanzen für Sender und Empfänger sowie den
SionnaSpectrumPropagationLossModel-Adapter. Die Trennung der beiden
PHY-Helper hält auch \(N_\mathrm{tx}\ne N_\mathrm{rx}\) darstellbar. Apply
validiert zuerst erneut den vollständigen gespeicherten Vertrag und verändert
danach ausschließlich die explizit übergebenen Objekte:

    SionnaMimoHelper mimo(configuration);
    mimo.Apply(sionna, txPhy, rxPhy, spectrumModel);

Die Zuordnung ist eindeutig:

- txArray und rxArray werden auf die bestehenden
  ConfigureTransmitArray-/ConfigureReceiveArray-Aufrufe abgebildet;
- numTxAntennas beziehungsweise numRxAntennas setzen das Antennenzahlattribut
  des jeweiligen SpectrumWifiPhyHelper;
- maxNss setzt auf beiden Endpunkten MaxSupportedTxSpatialStreams und
  MaxSupportedRxSpatialStreams;
- receiverNoiseFigureDb setzt sowohl WifiPhy::RxNoiseFigure als auch den
  expliziten Rauschzahlwert des MIMO-Spectrumadapters;
- die vollständige EESM-Map ersetzt atomar die bisherige Adapterkonfiguration,
  sodass beim erneuten Anwenden keine veralteten MCS-Betas zurückbleiben;
- eine durch SelectPrecoding gespeicherte MRT-/SVD-Auswahl ersetzt den festen
  Adapter-Precoder vollständig und hat ausschließlich im Modus SU_BEAMFORMING
  Vorrang;
- precodingMatrix ersetzt den festen Adapter-Precoder vollständig. Fehlt der
  optionale Wert in einem Nicht-Beamformingmodus, wird ein zuvor gesetztes
  W[k] gelöscht und der Phase-2-Pfad wiederhergestellt.

Linearer MMSE, gemeinsame Unit-Average-Pair-Power-Normalisierung und die
gewählte Effective-SINR-Abbildung bleiben unverändert. Festes oder ausgewähltes W[k] wählt ausschließlich die
bereits vorhandene \(H[k]W[k]\)-Überladung. Eine
abweichende Empfänger-, Normalisierungs- oder Effective-SINR-Auswahl wird
weiterhin vor Apply abgelehnt.

### 6.5 Knotenorientierung im IPC- und Serverpfad

NodeInfo besitzt das neue optionale Feld orientation mit Azimut, Elevation und
Rollwinkel in Grad. SionnaHelper trägt nur explizit konfigurierte
Knotenorientierungen ein. Der Python-Server prüft endliche Werte und dieselben
Winkelgrenzen wie die High-Level-API, konvertiert Grad mit

\[
  \boldsymbol\theta_\mathrm{rad}
  = \frac{\pi}{180}\boldsymbol\theta_\mathrm{deg}
\]

und verwendet die drei Eulerwinkel beim Anlegen jedes Transmitter- und
Receiver-Objekts im klassischen sowie im Look-ahead-Pfad. Das ausgelagerte
PopulateMimoConfiguration schreibt Array- und Orientierungsfelder sowohl für
Start als auch für den bytegenauen Integrationstest.

Fehlt orientation, verwendet der Server weiterhin exakt die bisherige
Konstante [0, -180, 0]. Der Wert wird bewusst nicht als neue API-Orientierung
interpretiert, sondern nur zur vollständigen Verhaltenskompatibilität alter
Nachrichten beibehalten. Ein alter SionnaHelper-Aufruf konfiguriert weder Array-
noch Orientierungsfelder und erzeugt deshalb weiterhin die bisherigen
1x1-Arrays und die bisherige Serverausrichtung.

### 6.6 Benutzbarkeit, Beispiele und Migration

Für eine 1x1-Verbindung reicht der Defaultvertrag. Er behält SISO, je eine
TX-/RX-Antenne, NSS eins, 7 dB Rauschzahl und die bisherigen Arraymuster bei.
Für HE-Nutzdaten installiert der Adapter den allgemeinen BER-Wrapper
(Abschnitt 5.20); `LEGACY_SISO` erhält explizit den früheren skalaren Pfad.
Ein EESM-Beta ist nicht erforderlich:

    SionnaMimoConfiguration configuration;
    SionnaMimoHelper mimo(configuration);
    mimo.ApplyForHeMcs(mcs, sionna, txPhy, rxPhy, spectrumModel);

Das kleinste Vollrang-2x2-Beispiel verwendet zwei vertikale Elemente je Array,
und zwei offene Spatial Streams. Mit der Defaultabbildung ist kein Beta nötig;
nur bei `effectiveSinrModel = EESM` kommt ein kalibriertes Beta für den
verwendeten HE-MCS hinzu (letzte Zeile):

    SionnaMimoConfiguration configuration;
    configuration.mode = SionnaMimoMode::SU_MIMO_SPATIAL_MULTIPLEXING;
    configuration.txArray.numColumns = 2;
    configuration.rxArray.numColumns = 2;
    configuration.numTxAntennas = 2;
    configuration.numRxAntennas = 2;
    configuration.maxNss = 2;
    // nur bei configuration.effectiveSinrModel = SionnaMimoEffectiveSinrModel::EESM:
    // configuration.eesmBetaLinear.emplace(mcs, betaFromCalibration);

    SionnaMimoHelper mimo(configuration);
    mimo.ApplyForHeMcs(mcs, sionna, txPhy, rxPhy, spectrumModel);

Eine feste 2x1-Streamauswahl auf einem 2x2-Kanal ergänzt ausschließlich
maxNss und den normalisierten Precoder:

    configuration.maxNss = 1;
    configuration.precodingMatrix = MimoPrecodingMatrix::FrequencyFlat(
        numSubcarriers, 2, 1, {{1.0, 0.0}, {0.0, 0.0}});

    SionnaMimoHelper mimo(configuration);
    mimo.ApplyForHeMcs(mcs, sionna, txPhy, rxPhy, spectrumModel);

Für frequenzselektives Precoding wird stattdessen der
MimoPrecodingMatrix-Konstruktor mit
\(N_\mathrm{sc}N_\mathrm{tx}N_s\) Koeffizienten in sc/tx/stream-Reihenfolge
verwendet. Beide Varianten durchlaufen dieselbe Validierung und denselben
Adapterpfad.

ApplyForHeMcs führt zuerst ValidateForHeMcs aus. Ein ungültiger MCS oder ein
im EESM-Modus fehlendes Beta bricht daher mit std::invalid_argument und einem
SionnaMimoHelper-Präfix ab, bevor SionnaHelper, die beiden PHY-Helper oder der
Spectrumadapter verändert werden. Apply bleibt für vorhandenen Code erhalten,
wenn der verwendete MCS an dieser Stelle noch nicht bekannt ist.

Das Programm ns3_wifi_sumimo_minimal.cc enthält die vollständigen
helperkonfigurierten 1x1-, offenen Vollrang-2x2-, Identitäts-Precoding- und
2x1-Streamauswahlszenarien. Es verbindet sie über eine feste normalisierte CFR
mit dem echten UDP-/SpectrumWifiPhy-Pfad und behält zusätzlich den
Phase-1-Rang-1-Vergleich:

    ./ns3 run "ns3_wifi_sumimo_minimal \
      --mcs=5 --referenceSnrDb=20 --packetSize=1200 \
      --eesmBetaLinear=<kalibrierter-linearer-Wert>"

Der feste Kanal ersetzt in diesem reproduzierbaren Beispiel nur die
Kanalquelle. Array, Antennenzahlen, NSS, Rauschzahl und EESM werden nicht am
Adapter oder PHY gesetzt, sondern ausschließlich mit SionnaMimoHelper.

Für die Migration eines bestehenden Programms werden die manuellen Aufrufe
ConfigureTransmitArray, ConfigureReceiveArray, die PHY-Attribute Antennas,
MaxSupportedTxSpatialStreams, MaxSupportedRxSpatialStreams und RxNoiseFigure
sowie SetReceiverNoiseFigureDb/SetEesmBeta am Spectrumadapter durch genau eine
SionnaMimoConfiguration und ApplyForHeMcs ersetzt. SionnaHelper::Configure,
SetMode, Start und Destroy, der PropagationCache sowie die normale
SpectrumChannel-Verdrahtung bleiben unverändert. Ein Programm, das weiterhin
nur SionnaHelper verwendet, nimmt damit unverändert den bisherigen
1x1-Defaultpfad.

Für SU unterstützt der Helper SISO, offenen SU-MIMO,
festes benutzergegebenes Precoding und explizites SU-Beamforming mit MRT oder
SVD. Für festes W[k] gilt weiterhin
\(1\leq N_s\leq\min(N_\mathrm{tx},N_\mathrm{rx})\). Die MRT-Fabrik erzeugt
für eine explizit übergebene perfekte MISO-CFR ein normiertes Ein-Stream-W[k].
Die SVD-Fabrik erzeugt aus einer allgemeinen perfekten CFR ein festes W[k] für
explizit gewählte, numerisch tragfähige Eigenmoden; gleiche Leistung bleibt
Standard und räumliche Wasserfüllung ist eine explizite Option. Beide Fabriken
verwenden anschließend unverändert den festen Precodingpfad. Linearer MMSE,
gemeinsame Unit-Average-Pair-Power-Normalisierung der CFR und die gewählte
Effective-SINR-Abbildung bleiben unverändert. MimoCompressedBeamformingFeedback,
MimoFeedbackReconstruction und MimoFeedbackDiagnostics bilden nun den
getrennten Feedbackpfad. MimoCsiAgingModel liefert einen festen
Precoder-Schnappschuss mit explizitem Zeitbezug und zwingt für die
Linkberechnung eine separate Übertragungskanal-Matrix. Der Helper kapselt
diese wertbasierten Ergebnisse unverändert; sie bleiben auch ohne Simulator
testbar. Typische eindeutige Fehler sind:

- SionnaMimoHelper: open-loop SU-MIMO uses one stream per TX antenna bei
  widersprüchlichem maxNss;
- SionnaMimoHelper: SU beamforming requires an explicit MRT or SVD
  configuration bei fehlender Auswahlmethode;
- SionnaMimoHelper: water-filling cannot be combined with quantized feedback
  or CSI aging für nicht darstellbare Vertragskombinationen;
- SionnaMimoHelper: SU beamforming must select a channel-dependent precoder
  before Apply bei fehlendem CSI-Auswahlschritt;
- SionnaMimoHelper: ... requires an explicit EESM beta for HE MCS ... bei
  explizit gewähltem EESM ohne Beta für den verwendeten MCS;
- SionnaMimoHelper: maximum NSS must equal the fixed-precoding stream
  dimension bei widersprüchlicher Helper-Konfiguration;
- WifiTxVector NSS must equal the transmitted stream dimension, falls
  WifiTxVector und W-Spalten beziehungsweise der alte offene TX-Pfad
  widersprüchlich sind;
- MimoPrecodingMatrix: MRT requires exactly one RX antenna beziehungsweise
  ... a non-zero channel on every subcarrier für mehrdeutige oder nicht
  normierbare MRT-Eingaben;
- MimoPrecodingMatrix: SVD stream count must be in ... beziehungsweise
  ... requested ... streams but subcarrier ... has numerical rank ... für
  ungültige Streamwahl oder Rangverlust sowie eindeutige Meldungen für nicht
  endliche CFR-, SNR-, Rausch- und Allokationseingaben.
- MimoCsiFeedback: SU compressed feedback requires a semi-unitary
  equal-power precoder beziehungsweise ... angle index exceeds the selected
  codebook width für nicht darstellbare Leistung oder ungültige Indizes;
- MimoCsiFeedback: CSI timestamp does not match update interval and feedback
  delay beziehungsweise ... no CSI feedback is available ... für einen
  off-grid oder noch nicht verfügbaren Schätzzeitpunkt.


### 6.7 Kanalabhängige Auswahl, Diagnose und Phasenbeispiel

SionnaMimoBeamformingConfiguration bündelt die explizite Methode MRT oder
SVD, die unveränderten MimoSvdPrecodingOptions, MimoFeedbackConfiguration und
MimoCsiTimingConfiguration. SionnaMimoPrecodingSelection besitzt den
ausgewählten festen Precoder, CSI- und Sendezeitpunkt, CSI-Alter und, sofern
vorhanden, die ursprünglichen SVD- und Feedback-/Alterungsergebnisse. Der
Helper berechnet oder interpretiert diese Diagnosen nicht neu.

    configuration.mode = SionnaMimoMode::SU_BEAMFORMING;
    configuration.maxNss = 1;
    configuration.beamforming = SionnaMimoBeamformingConfiguration{};
    configuration.beamforming->method = SionnaMimoBeamformingMethod::SVD;
    configuration.beamforming->feedback.codebook = MimoFeedbackCodebook::SU_FINE;
    configuration.beamforming->csiTiming.updateInterval = MilliSeconds(5);
    configuration.beamforming->csiTiming.feedbackDelay = MilliSeconds(2);

    SionnaMimoHelper mimo(configuration);
    const auto& selection = mimo.SelectPrecoding(
        channelEstimateAtCsiTime,
        txNodeId, rxNodeId,
        csiTimestamp, transmissionTimestamp);
    mimo.ApplyForHeMcs(mcs, sionna, txPhy, rxPhy, spectrumModel);

SelectPrecoding validiert Konfiguration, CSI-Dimensionen und Zeitraster,
erstellt das Ergebnis zunächst als lokalen Kandidaten und ersetzt den
gespeicherten Zustand erst nach vollständigem Erfolg. SetConfiguration sowie
Änderungen einer Knotenorientierung verwerfen die Auswahl. Apply lehnt
SU_BEAMFORMING ohne vorherige Auswahl ab und installiert sonst ausschließlich
selection.GetPrecodingMatrix() durch SetPrecodingMatrix. Der Adapter, das
Signalmodell, die Leistungsnorm \(\Vert W[k]\Vert_F^2=N_s\) und die
1x1-/Open-Loop-/Festprecodingpfade bleiben unverändert.

Das neue Programm ns3_wifi_sumimo_precoding.cc führt vier getrennte
UDP-/SpectrumWifiPhy-CPU-Läufe aus. Open Loop und SVD verwenden denselben
normalisierten 2x2-Kanal; fester Precoder und MRT verwenden denselben
2x1-MISO-Kanal, sodass der MRT-Gewinn direkt gegen die erste feste Antenne
vergleichbar ist. Alle Fälle verwenden dieselbe Gesamtleistung \(P\); die
unterschiedlichen Frobeniusnormen \(\sqrt{N_s}\) kompensiert das unveränderte
Signalmodell durch \(P/N_s\).

    ./ns3 run "ns3_wifi_sumimo_precoding \
      --mcs=5 --referenceSnrDb=16 --packetSize=1200 \
      --eesmBetaLinear=2"

Der Referenzlauf liefert für festes W[k] 16,000000 dB und 24,931200 Mbit/s,
für MRT den analytischen Gewinn auf 19,010300 dB und 68,582400 Mbit/s und für
Ein-Stream-SVD 21,563025 dB und 68,697600 Mbit/s. Die Precodingnorm bleibt in
allen Ein-Stream-Fällen eins; Open Loop verwendet bei zwei Streams
\(\sqrt 2\). Das Beispiel bricht ab, falls die Gesamtleistungsidentität, die
analytische MRT-SINR oder der ideale SVD-Gewinn verletzt wird.

Quantisierung und Alterung sind keine versteckten Defaults, sondern
ausdrückliche Optionen:

    ./ns3 run "ns3_wifi_sumimo_precoding \
      --mcs=5 --eesmBetaLinear=2 --quantization=coarse \
      --csiUpdateIntervalMs=5 --feedbackDelayMs=2 \
      --transmissionTimeMs=13 --agingRotationDegrees=25"

quantization akzeptiert none, coarse und fine.
csiUpdateIntervalMs, feedbackDelayMs und transmissionTimeMs bestimmen
den nach Abschnitt 5.12 zulässigen CSI-Zeitstempel;
agingRotationDegrees verändert ausschließlich den aktuellen Sendekanal.
Wasserfüllung wird separat und weiterhin nur mit unquantisiertem aktuellem
CSI aktiviert:

    ./ns3 run "ns3_wifi_sumimo_precoding \
      --mcs=5 --eesmBetaLinear=2 --svdStreams=2 --waterFilling=1"

Jede Ausgabezeile besteht aus whitespace-getrennten schlüssel=wert-Feldern.
Die configuration-Zeile enthält Referenz-SNR, konstante Gesamtleistung,
Quantisierung, Wasserfüllschalter, Aktualisierungsintervall,
Feedbackverzögerung, CSI-Alter, kontrollierte Kanalrotation und das explizite
EESM-Beta. Jede scenario-Zeile enthält mindestens:

- throughput_mbps, expected_throughput_mbps und per;
- stream_sinr_db als kommaseparierte Streamliste sowie
  effective_sinr_db;
- channel_rank, precoding_norm und power_fractions;
- csi_age_ns, wobei -1 einen nicht-CSI-basierten Modus bezeichnet;
- feedback_bits, chordal_error und rms_coefficient_error.

Eine abschließende validation=PASS-Zeile macht den Prozessstatus zusätzlich
maschinenlesbar. Die ExampleAsTest-Referenzdateien fixieren alle Felder für
den idealen, quantisiert-gealterten und Wasserfüllungsfall.

Die Migration ist additiv: Bestehende SISO-, Open-Loop- und
Festprecodingprogramme ändern weder Modus noch Aufrufreihenfolge. Nur
kanalabhängige Programme wählen SU_BEAMFORMING, füllen beamforming, rufen
nach Vorliegen einer expliziten CSI-Matrix einmal SelectPrecoding auf und
verwenden danach das bestehende ApplyForHeMcs. ClearSelectedPrecoding
ermöglicht eine bewusste Neuwahl. Es gibt weiterhin keinen automatischen
Simulator-Timer, keine implizite CSI-Abfrage und keinen MAC-Feedbacktransport;
diese Grenzen verhindern, dass das explizite Forschungsmodell eine
vollständige 802.11-Soundingprozedur vortäuscht.

### 6.8 Downlink-MU-Installation

`InstallDownlink` wird nach dem Erzeugen der Geräte und vor `Simulator::Run()`
aufgerufen. Die Konfiguration verlangt `mode = MU_MIMO` und eine explizite
`dlMu`-Laufzeitkonfiguration (Gruppierung, Precoder, CSI-Zeitachse):

    SionnaMimoConfiguration c;
    c.mode = SionnaMimoMode::MU_MIMO;
    c.txArray.numColumns = 8;  c.numTxAntennas = 8;   // AP
    c.numRxAntennas = 1;       c.maxNss = 1;           // je Station
    c.dlMu = DlMuMimoRuntimeConfiguration{};
    c.dlMu->groupingMode = DlMuMimoGroupingMode::FIXED;
    c.dlMu->requestedUserIds = {1, 2, 3, 4};           // Obergrenze
    c.dlMu->precoder = DlMuMimoRuntimePrecoder::ZERO_FORCING;

    SionnaMimoHelper(c).InstallDownlink(apDevice, bindings, spectrumModel,
        provider, SionnaMimoDownlinkScheduling::MU_ADAPTIVE, diagnostic,
        SionnaMimoDownlinkRateControl::IDEAL_CSI);

- `bindings` ordnet jedem Stationsgerät eine stabile Nutzer-ID zu; die STA-ID
  (AID) löst der AP zur Laufzeit auf.
- `provider` ist eine `std::function<MultiUserChannelSnapshot(Time)>` und
  liefert für einen exakten Zeitpunkt den gerichteten Downlink-Snapshot aller
  gebundenen Nutzer (Abschnitt 4.5). Der Scheduler fragt $t_\mathrm{csi}$ und
  $t_\mathrm{tx}$ ab. `SionnaMimoHelper::CreateCacheSnapshotProvider(cache,
  apNode, staNodes)` liefert einen Standardprovider über einen
  `SionnaPropagationCache`: Nutzer-IDs 1 bis N in der Reihenfolge der
  Stationen, gerichtete CFR und Wideband-Verlust vom AP, eingefroren je
  Simulatorzeit, nur $t$ gleich der aktuellen Simulatorzeit, Raster- und
  Antennenprüfung gegen die aktuelle Kanalbreite des AP und die
  Empfangsarray-Identität aus `rxArray` der Konfiguration. Abweichungen lösen
  `std::invalid_argument` aus. Das MU-Performanzbeispiel verwendet diesen
  Provider; synthetische Provider mit CSI-Alterung bleiben Anwendungscode.
- `scheduling` und `rateControl` sind in Abschnitt 5.22 beschrieben;
  `diagnostic` ist optional.

`InstallDownlink` lehnt mit `std::invalid_argument` und dem Präfix
`SionnaMimoHelper` ab, wenn

- der Modus nicht `MU_MIMO` ist oder `dlMu` fehlt;
- der AP keine HE-Konfiguration oder keine `SpectrumWifiPhy` besitzt oder seine
  Antennenzahl nicht `numTxAntennas` entspricht;
- weniger als zwei Bindungen, doppelte Nutzer oder Geräte oder Stationen mit
  mehr als einer Antenne oder einem Stream vorliegen;
- die Gruppengröße (feste Nutzerliste beziehungsweise `requestedGroupSize`)
  außerhalb von 2 bis $\min(N_\mathrm{tx}, \text{Bindungen},
  \text{AP-MaxTxNss})$ liegt;
- `MU_ADAPTIVE` ohne `IDEAL_CSI` oder mit festem Precoder gewählt wird;
- `IDEAL_CSI` mit festem Precoder oder einem anderen Gruppierungsmodus als
  `FIXED` gewählt wird.

Ein EESM-Beta ist nur bei `effectiveSinrModel = EESM` für jeden verwendeten
MCS nötig.

**Kanalverdrahtung.** Der Sionna-Spectrumadapter muss das einzige
`SpectrumPropagationLossModel` des Kanals sein. In ns-3.40 übergibt
`SpectrumPropagationLossModel::CalcRxPowerSpectralDensity` dem nächsten Modell
einer Kette die ursprünglichen Signalparameter und ersetzt das Ergebnis; die
äquivalente PSD des Adapters ginge dabei verloren. Pfadverlust gehört deshalb
in ein skalares `PropagationLossModel` (zum Beispiel `SionnaPropagationLossModel`,
`MatrixPropagationLossModel` oder `FixedRssLossModel`), das ns-3 vor dem
Spectrummodell anwendet. Der Adapter rechnet mit dem bereits gedämpften
Empfangsspektrum und dem `widebandLossDb` des Snapshots auf die Sendeleistung
zurück. Das MU-Beispiel `ns3_wifi_mumimo.cc` verwendet dafür
`MatrixPropagationLossModel` mit 60 dB Standardverlust. Mit seiner früheren
Verdrahtung (konstantes Spectrummodell vor dem Adapter) empfing die PHY in allen
32 Nutzerfällen dieselben −60,02 dBm, unabhängig von Verfahren und Kanal
(Protokoll 7.20).

## 7. Validierung

Datierte Läufe, Messwerte und Abnahmebelege stehen im
[Entwicklungs- und Validierungsprotokoll](mimo-entwicklung-und-validierung.md)
(Abschnitte 7.1–7.31). Hier steht der dauerhaft gültige Prüfumfang.

| Suite oder Prüfung | Inhalt |
| --- | --- |
| `sionna` | Datenvertrag, Cache, Standard-Snapshotprovider, SU-Adapter, MMSE und Precoding; DL-MMSE-Precoder gegen RZF, ZF und Matched-Filter; ZF/MMSE mit zwei Streams je Nutzer und Helpergrenzen für Mehrantennen-Stationen; zwei APs mit unabhängigen MU-Zuständen und Kanälen auf einem Kanal; echte HE-SU- und HE-DL-MU-Empfänge über `MultiModelSpectrumChannel` einschließlich korreliertem Fehlerfall und Mithörer |
| `dl-mu-mimo-ru` | DL-MU-Kern: RU-Gruppenleistung, relative Gewichte, Tonauswahl, Invarianz außerhalb der RU |
| `he-dl-mu-spectrum-ru` | belegte RU-Töne, Präambelraster 312,5/78,125 kHz, Mithörer und fremder AP |
| `dl-mu-mimo-runtime` | Laufzeit-CSI, feste und korrelationsbasierte Gruppen, ZF/RZF/MMSE, quantisierte MU-Rückmeldung, Negativfälle; Scheduler-TxVector mit LDPC bei 40/80/160 MHz, Ablehnung von BCC auf 484 Tönen, GI 1600/3200 ns mit `IDEAL_CSI`; TypeId, Attribute, Zähler und `Decision`-Trace des Schedulers; LDPC-Codierung nach `ResetTxVector()`; SU-Fallback-MRT mit gealterter CSI gleich $2\rho\cos^2(\pi f d)$; Sounding auf festem Kanal: Belegung innerhalb 1 % von $T_\mathrm{sound}/T_s$, jede HE-MU-PPDU mit der CSI vom Beginn des letzten Soundings; zwei Stationen mit je zwei Antennen erhalten je $N_\mathrm{SS}=2$ |
| `ul-mu-mimo`, `he-ul-mu-mimo-phy-adapter` | UL-ZF/MMSE-Kern, HE-TB-/Triggeradapter, fehlende und nicht gleichzeitige Nutzer |
| `he-effective-sinr-mapping` | BER-Formen, Inverse, AWGN-Parität von 22 MCS-/Codierungspaaren, SU/MU-Anwendung |
| `sionna-mimo-csi-feedback` | Givens-Feedback, Quantisierung, CSI-Zeitachse; HE-MU-Feedbacktöne, Berichtsgröße und bitgenaue Winkel gegen die NumPy-Referenz; Schätzung ohne Quantisierung gleich perfekter CSI, IUI fällt mit feinerem Codebook und dichterer Gruppierung, Delta-SNR-Rundung; $T_\mathrm{sound}$ gegen die Python-Referenz für 2/4/8 Stationen bei 20/40/80 MHz, Ablehnung eines Berichts über 5,5 ms |
| `sionna-ideal-rate` | ideale SU-Ratenwahl: Rang-1-Kanal wählt NSS 1, gut konditionierter Kanal bei hoher SNR vollen Rang, beide gleich dem Offline-Argmax; gesättigter Lauf auf fester 4×4-CFR mit konstanter Argmax-Rate und PER-Prüfung |
| `sionna-example-*` | ExampleAsTest-Referenzen: SU-Minimal, SU-Precoding positiv und negativ, Helper-Negativfälle, MU-Vergleich |
| Python | `tests.test_mimo_data_contract`, `tests.unit_tests`, `tests/test_imports.py`, Werkzeugtests unter `tools/` |
| Phase 5 | `tools/run_cpu_regressions.py` gegen die versionierten Referenzen unter `data/` |
| MATLAB | unabhängige Gegenprüfungen in `doc/mu-mimo-matlab-validation.md` und `doc/he-error-matlab-validation.md` |

Die letzten dokumentierten Gesamtläufe stehen in den Protokollabschnitten 7.18
(9. November 2026, sieben native Suites) und 7.19 (10. November 2026); der
Phase-6-Prüfumfang lief zuletzt am 2. Dezember 2026 (Abschnitt 7.28); die
Fälle der Teilphase 6.7 kamen am 3. Dezember 2026 hinzu (Abschnitt 7.30), die
der Teilphase 6.9 am 8. Dezember 2026 (Abschnitt 7.31).

### 7.1 Konsistenzprüfung des MU-Beispiels

`examples/ns3_wifi_mumimo.cc` vergleicht mit `--verify=1` die Paketfehler der
PHY mit dem Modell des Adapters. Je Fall (Verfahren, Kanal, CSI-Zeit) und
Nutzer $u$ zählt das Beispiel nur HE-Nutzlastdekodierungen von QoS-Daten, die
an $u$ adressiert sind:

- $n_u$: Nutzlastenden (`RxOk` plus `RxError` des `WifiPhyStateHelper`),
- $f_u$: fehlgeschlagene Nutzlasten (`RxError`),
- $d_u$: Verwerfungen vor der Nutzlast (`PhyRxDrop`, Spalte `dropped`). Sie
  gehören nicht zur Modell-PER und nicht zur Prüfung.

In ns-3.40 meldet eine fehlgeschlagene Nutzlastdekodierung nur `RxError`
(`PhyEntity::RxPayloadFailed`, `HePhy::RxPayloadFailed`). `PhyRxDrop` umfasst
Präambel-, Header- und Belegtfälle. `RxOk` und `RxError` liefern die PSDU; HE
sendet ein einzelnes MPDU als S-MPDU, deshalb entfernt das Beispiel vor dem
Lesen des MAC-Headers den A-MPDU-Subframe-Header.

Jedem Nutzlastende wird das Adapterergebnis derselben PPDU zugeordnet
(`MimoRx` beziehungsweise `DlMuMimoRx`, nur vom AP an diese Station) sowie die
Empfangsleistung aus `SignalArrival`. Der AP sendet nie zwei PPDUs zugleich,
deshalb gehört der jeweils letzte Wert zur PPDU des folgenden Nutzlastendes.
Fehlt einer der beiden Werte, bricht das Beispiel ab. Mitgehörte SU-PPDUs an
die andere Station gehen nicht ein. Über die $n_u$ PPDUs mit Modell-PER
$p_{u,i}$, effektiver SINR $\gamma_{u,i}$ und PHY-Empfangsleistung $P_{u,i}$
berichtet das Beispiel

\[
  \bar p_u = \frac{1}{n_u}\sum_{i=1}^{n_u} p_{u,i},\qquad
  \bar\gamma_{u,\mathrm{dB}} = \frac{1}{n_u}\sum_{i=1}^{n_u}
    10\log_{10}\gamma_{u,i},\qquad
  \bar P_u = \frac{1}{n_u}\sum_{i=1}^{n_u} P_{u,i}
\]

als `model_PER`, `stream_SINR_dB` und `rx_power_dBm`; Nutz- und
Interferenzleistung sind ebenfalls Mittelwerte. Die SINR wird in dB gemittelt,
weil sonst eine einzelne SU-PPDU zu Beginn eines MU-Laufs den Mittelwert
bestimmt.

**PER-Prüfung.** Mit der Binomialverteilungsfunktion $F(k; n, p)$ ist der
zweiseitige 99-%-Annahmebereich

\[
  k_\mathrm{lo} = \min\{k : F(k; n_u, \bar p_u) > 0{,}005\},\qquad
  k_\mathrm{hi} = \min\{k : F(k; n_u, \bar p_u) \ge 0{,}995\},
\]

also $P(X < k_\mathrm{lo}) \le 0{,}005$ und $P(X > k_\mathrm{hi}) \le 0{,}005$.
Bei $\bar p_u = 0$ ist der Bereich $\{0\}$, bei $\bar p_u = 1$ ist er
$\{n_u\}$. Gefordert ist $k_\mathrm{lo} \le f_u \le k_\mathrm{hi}$ in allen
zeitinvarianten Fällen: SU-MRT, ZF und RZF mit aktueller CSI auf dem
orthogonalen und dem korrelierten Kanal, zusammen 12 Nutzer. Der feste Precoder
sieht einen rotierenden Kanal, gealterte CSI ändert die SINR von PPDU zu PPDU;
diese Fälle werden nur berichtet (`per_check=unchecked`). Bei
unterschiedlichen $p_{u,i}$ ist die Fehlerzahl poisson-binomial verteilt und
konzentrierter als die Binomialverteilung mit gleichem Mittel. Der Bereich ist
dort also konservativ.

**SU-MRT-SINR.** Mit aktueller CSI erreicht MRT auf dem Kanal
$h = [1, e^{j\theta}]$ die SINR $\gamma = \lVert h\rVert^2 \rho = 2\rho$ mit

\[
  \rho = \frac{P_\mathrm{tx}}{L\,k_\mathrm{B} T B F},\qquad
  P_\mathrm{tx} = 1\ \mathrm{mW},\ L = 10^{6},\ T = 290\ \mathrm{K},\
  B = 20\ \mathrm{MHz},\ F = 10^{0{,}7},
\]

$k_\mathrm{B} = 1{,}3803\cdot 10^{-23}$ J/K wie in ns-3, also
$10\log_{10}(2\rho) = 36{,}976285$ dB. Die mittlere SINR beider SU-Nutzer muss
auf beiden Kanälen auf $10^{-6}$ dB übereinstimmen. Die bisherigen
`--verify`-Bedingungen (Airtime-Gewinn, SINR-Ordnung, Uplink) gelten weiter.
Die Ausgabezeile `validation=` nennt jede Prüfgruppe einzeln.

Der Befund vom 19. November 2026 (Referenzlog ohne PHY-Wirkung der
MU-Abstraktion) ist mit Teilphase 6.1 geschlossen. Die Ursache war
zweifach: Die Kanalverdrahtung verwarf die PSD des Adapters (Abschnitt 6.8),
und das Beispiel zählte nur `PhyRxDrop`, sah also nie einen
Nutzlastfehler. Nicht betroffen waren die PHY-Empfangstests der Suite
`sionna`, die SU-Beispiele und die Performanzbeispiele, denn sie verwenden ein
Spectrummodell mit skalarem Pfadverlust. Messwerte vor und nach der Korrektur
stehen im Protokoll, Abschnitt 7.20.

## 8. Bekannte Grenzen

**Kanal und IPC**

- Der Server verwendet ein gemeinsames TX- und ein gemeinsames RX-Array. Der
  Snapshotvertrag (Abschnitt 4.5) kann heterogene RX-Geometrien abbilden, das
  Raytracing nicht: Auch Sionna RT 2.2.0 kennt nur szenenweite Arrays
  (`scene.tx_array`, `scene.rx_array`).
- Knoten ohne explizite Orientierung behalten die Serverorientierung
  [0, −180, 0].
- Der reziproke Rückkanal (Abschnitt 5.21) ist ideale Portreziprozität ohne
  RF-Kalibrierfehler und keine unabhängige Uplink-Messung.

**Empfänger und PHY-Kopplung**

- Perfekte RX-Kanalkenntnis, ideale Synchronisation, keine
  Kanalschätzfehler.
- Externe Interferenz (andere Sender, fremde BSS) wirkt skalar nach der
  Detektion; ihre räumliche und frequenzabhängige Kovarianz ist nicht
  modelliert. Für Mithörer und fremde Empfänger erscheint eine MU-PPDU mit der
  Gleichleistungsannahme je Sendeantenne statt mit ihrem Strahlmuster.
- Nicht-HE-Kontrollrahmen und gemeinsame Präambel verwenden das erste
  RX-Antennenpaar beziehungsweise gleiche Leistung je Sendeantenne.
- MU-Zustand, Übertragungssnapshot und SU-Precoder gelten je Sender
  (Abschnitt 5.15). Das SU-Performanzbeispiel setzt weiterhin den
  Standardprecoder, der für alle Sender ohne eigenen gilt; mehrere APs mit
  SU-Precoding brauchen deshalb die Variante mit Node-ID.
- Der Adapter muss das einzige `SpectrumPropagationLossModel` des Kanals sein
  (Abschnitt 6.8).
- Die Rauschzahl muss am Adapter und an der PHY identisch sein; ns-3.40 macht
  `RxNoiseFigure` nicht lesbar. `SionnaMimoHelper` setzt beide.

**SU-MIMO**

- MRT nur für perfektes aktuelles MISO-CSI mit einem Stream. Quantisierung und
  CSI-Alterung nur für Gleichleistungs-SVD; Wasserfüllung nur mit
  unquantisiertem aktuellem CSI.
- Der Helper speichert einen Precoder-Schnappschuss; es gibt keinen
  automatischen Sounding-Ablauf, keinen MAC-Feedbacktransport und keinen
  Precodercache je Link oder Paket.
- Minstrel-HT exploriert NSS und MCS langsam und bewertet mit der Dauer des
  ersten MPDUs; bei vielen Antennen begrenzt das den Durchsatz deutlich
  (Protokoll 7.19).

**Downlink-MU-MIMO**

- Alle Stationen haben dieselbe Antennenzahl $N_r\leq4$ und je Antenne einen
  Stream (Abschnitt 5.27); Gruppen von 2 Nutzern bis $U N_r=N_\mathrm{tx}$,
  Vollband-RU; kein OFDMA mit MU-MIMO, keine Blockdiagonalisierung.
- MU-Rückmeldung `PERFECT_CHANNEL` oder `QUANTIZED_CHANNEL` (Abschnitt 5.25):
  eine Empfangsantenne, $N_g$ 4/16 nur bei 20/40/80 MHz, mittlere SNR
  unquantisiert, Feedbacktöne nicht gegen die IEEE-Tabelle geprüft.
  Rekonstruierte SU-Precoder werden abgelehnt.
- Sounding (Abschnitt 5.26) ist optional. Ohne Sounding kostet die
  Rückmeldung keine Sendezeit und die CSI ist aktuell. Mit Sounding: keine
  NDPA-/NDP-Rahmen und kein MAC-Feedbacktransport, alle MU-Stationen werden
  sondiert, eine Bericht-MCS für alle, keine Packet Extension, keine
  verlorenen Berichte; die CSI zählt ab Sequenzbeginn statt ab NDP.
- ZF und RZF arbeiten auf der einheitsnormierten CFR. Für ZF ist das
  unerheblich, weil Zeilenskalierung nur die Spaltennormen ändert. RZF mit
  frei gewähltem $\alpha$ ist bei ungleichen Pfadverlusten kein
  MMSE-Precoder; dafür gibt es den SNR-gewichteten MMSE-Precoder (Abschnitt
  5.14). Er gleicht bei ungleichen $\rho_u$ die SINR an und maximiert nicht
  die Summenrate.
- Die Leistungsnorm ist eine Summenleistung je Subcarrier; eine Grenze je
  Sendeantenne gibt es nicht.
- ns-3.40 führt im TxVector ein LDPC-Kennzeichen für alle Nutzer; eine
  gemischte Codierung je Nutzer (HE-SIG-B erlaubt sie) ist nicht darstellbar.
  Eine Gruppe verwendet deshalb LDPC nur, wenn alle Mitglieder es unterstützen.
- `IDEAL_CSI` und `SionnaIdealRateWifiManager` sind Genie-Ratenwahlen mit
  Kenntnis von Kanal, Empfangsgewinn und Fehlermodell der Station. Der Manager
  bewertet eine feste PSDU-Größe statt der tatsächlichen Aggregation.
- Die geprüften Fälle der PER-Prüfung im MU-Beispiel liegen bei MCS 5 bei
  einer Modell-PER von nahezu 0 oder 1. Den Zwischenbereich zeigen dort nur die
  ungeprüften Fälle mit festem Precoder (Abschnitt 7.1).

**Uplink-MU-MIMO**

- Nur wertbasierter Kern und HE-TB-Adapter; `ComputeUlMuInfo` des
  Downlink-Schedulers liefert keine Trigger, ein UL-MU-Ablauf im Simulator
  fehlt.
- Eine Sendeantenne und ein Stream je Station, ideale Synchronisation; die
  Gleichzeitigkeit gibt der Aufrufer über beobachtete Empfangsintervalle vor.

**Fehlerabbildung und Kalibrierung**

- Die mittlere uncodierte BER ist eine parameterfreie Näherung ohne
  universelle PER-Genauigkeit. Gegen den MCS-0-Piloten beträgt der mittlere
  absolute PER-Fehler 0,10 (AWGN) beziehungsweise 0,12 (frequenzselektiv),
  siehe Abschnitt 5.20.
- EESM benötigt explizite Betas je MCS; das kalibrierte Profil gilt nur für
  HE-MCS 0, BCC, 32 Byte, 1x1, 20 MHz und 800 ns GI.
- `TableBasedErrorRateModel` ist eine AWGN-Referenz; für BCC fällt MCS 10/11
  auf `YansErrorRateModel` zurück.
- Die MI-Kompression ist nur eine Diagnosemetrik.

**Vergleichbarkeit der Performanzbeispiele**

- Das MU-Performanzbeispiel verwendet standardmäßig adaptive Gruppen mit
  `IDEAL_CSI`-Raten; das SU-Performanzbeispiel verwendet Minstrel.
  Vergleichbare Ratenwahl ergibt `RATE_CONTROL=ideal` oder
  `RATE_CONTROL=minstrel` in beiden Runnern (Abschnitt 5.24). Die Option
  `ldpc` gilt im MU-Beispiel für SU und MU (Standard `false`, im SU-Beispiel
  `true`); `config.txt` nennt `suCoding` und `muCoding`. Ohne LDPC fällt MU
  oberhalb von 20 MHz vollständig auf SU zurück. Durchsatzunterschiede
  enthalten deshalb Ratenwahleffekte und, bei ungleicher `ldpc`-Einstellung,
  Codierungseffekte zusätzlich zum räumlichen Multiplexing.
- Die dokumentierten Läufe sind Einzel-Seed-Läufe mit statischen Positionen.

### 8.1 Nächste Schritte

Die oben genannten Grenzen mit dem größten Einfluss auf MU-Ergebnisse sind im
[Verbesserungsplan](mu-mimo-improvement-plan-2026-11-19.md) als Phase 6
eingeplant. Abgeschlossen sind 6.1 (PHY-Wirkung des MU-Beispiels und
PER-Konsistenzprüfung, Abschnitt 7.1), 6.2 (standardkonformer MU-TxVector),
6.3 (Scheduler als ns-3-Objekt mit Standardprovider), 6.4 (gleiche
Ratenwahlklasse für SU und MU, Abschnitt 5.24), 6.5 (senderbezogener
Adapterzustand, SU-Fallback mit CSI zu $t_\mathrm{csi}$), 6.6 (komprimierte
MU-Rückmeldung, Abschnitt 5.25), 6.7 (Sounding-Sendezeit und CSI-Alter,
Abschnitt 5.26), 6.8 (SNR-gewichtetes MMSE, Abschnitt 5.14) und 6.9
(Mehrantennen-Stationen, Abschnitt 5.27), dazu die Kernpatches für die
HE-Empfängercodierung und die BSRP-Antwort (Abschnitt 5.23). Offen sind
mehrere APs (6.10) und das Phasenbeispiel 6.11.
UL-MU im Simulationsablauf, strahlmusterabhängige Interferenz, koordinierte
Multi-AP-Verfahren und EHT bleiben danach offen.

## 9. Ausführung

Vom ns-3.40-Verzeichnis:

    ./ns3 configure --enable-examples --enable-tests
    ./ns3 build
    ./test.py -s sionna
    ./test.py -s dl-mu-mimo-ru
    ./test.py -s he-dl-mu-spectrum-ru
    ./test.py -s he-ul-mu-mimo-phy-adapter
    ./test.py -s ul-mu-mimo
    ./test.py -s he-effective-sinr-mapping
    ./test.py -s dl-mu-mimo-runtime
    ./test.py -s sionna-mimo-csi-feedback
    ./test.py -s sionna-ideal-rate
    ./test.py -s sionna-example-sumimo-minimal
    ./test.py -s sionna-example-mimo-helper-configuration-negative
    ./test.py -s sionna-example-mimo-helper-runtime-negative
    ./test.py -s sionna-example-sumimo-precoding
    ./test.py -s sionna-example-sumimo-precoding-negative
    ./test.py -s sionna-example-mumimo
    ./ns3 run "ns3_wifi_sumimo_minimal --eesmBetaLinear=2"
    ./ns3 run "ns3_wifi_sumimo_precoding --eesmBetaLinear=2"
    ./ns3 run "ns3_wifi_sumimo_precoding --eesmBetaLinear=2 \
      --quantization=coarse --csiUpdateIntervalMs=5 --feedbackDelayMs=2"

    ./ns3 run "ns3_wifi_mumimo --eesmBetaLinear=2 --rzfAlpha=0.25 --verify=1"

Die letzte Zeile prüft mit `--verify=1` unter anderem die Konsistenz von
Modell- und PHY-PER (Abschnitt 7.1).

Das Modul verlangt eine Protobuf-CMake-Konfiguration (`find_package(Protobuf
CONFIG)`); `libprotobuf-dev` 3.21 von Ubuntu liefert keine. Mit dem
conda-Paket `libprotobuf` 6.33.5 in `sionna-venv` wird der Cache einmalig
ergänzt:

    cmake -S . -B cmake-cache -DCMAKE_PREFIX_PATH=$CONDA_PREFIX \
      -DProtobuf_DIR=$CONDA_PREFIX/lib/cmake/protobuf

Die Sionna-gestützten Performanzbeispiele, ihre Shellrunner, Sweeps und
Optionen (Gruppierung, Ratenwahl, Rückkanal, Transport) sind in
`examples/performance-sionna-mumimo-monolith.md` und
`examples/performance-sionna-transport-comparison.md` beschrieben.
Sweeps über Szenarien, Ratenwahl, Sendeleistung und Antennenzahl steuert
`examples/watchdog-mimo.sh`; `--help` listet alle Einstellungen. Mit einer
Station akzeptiert das MU-Performanzbeispiel `antennaCount=1` als
SISO-Referenz und 2 bis 8 AP-Antennen mit MRT.

Phase 5 im dokumentierten CPU-Environment, jeweils mit neuem Ausgabeordner:

    ./ns3 build -j 2 test-runner sionna-test ns3_wifi_mimo_awgn_curve \
      ns3_wifi_sumimo_benchmark ns3_sionna_cache_ipc_benchmark
    python contrib/sionna/tools/run_cpu_regressions.py
    python contrib/sionna/tools/calibrate_eesm.py \
      --model-awgn contrib/sionna/data/he_mcs0_bcc_32_ns3_awgn.csv \
      --reference contrib/sionna/data/he_mcs0_bcc_32_matlab_r2026a.json \
      --output=/tmp/he-calibration.json
    python contrib/sionna/tools/benchmark_sumimo.py --output=/tmp/sumimo
    python contrib/sionna/tools/benchmark_rt_convergence.py --output=/tmp/convergence
    python contrib/sionna/tools/benchmark_cache_ipc.py --output=/tmp/cache-ipc
    python contrib/sionna/tools/benchmark_cache_ipc.py --workload-sweep \
      --output=/tmp/cache-workload

Der Konvergenzrunner bietet `--independent-spacing` und `--csi-aging`,
der IPC-Runner `--copy-profile`, `--storage-steps` und `--workload-steps`.
Jede Variante benötigt ihren eigenen leeren Ausgabeordner; Details und
Defaults stehen unter `--help`. `run_cpu_regressions.py` prüft die versionierten
Referenzen und native Kontrollen. Lokale Exporte werden zusätzlich über
`SUMIMO_BENCHMARK_RESULTS`, `SUMIMO_CONVERGENCE_RESULTS`, `SUMIMO_AGING_RESULTS`,
`CACHE_IPC_BENCHMARK_RESULTS` bzw. `CACHE_IPC_WORKLOAD_RESULTS` ausgewählt.
Frische RT-Läufe und lokale Studien bleiben separate Prüfungen.

Python-Vertrag und Server vom Verzeichnis contrib/sionna/model/ns3sionna:

    python -m pip install --upgrade -r requirements_cpuonly.txt
    python tests/test_imports.py
    conda run -n sionna-venv python -m unittest -v tests.test_mimo_data_contract
    conda run -n sionna-venv python -m unittest -v tests.unit_tests

R3-Abschluss, im vorhandenen Conda-CPU-Environment mit leerem Ausgabeordner:

    ./ns3 build -j 2 sionna-test ns3_wifi_sumimo_benchmark ns3_sionna_cache_ipc_benchmark
    python contrib/sionna/tools/benchmark_mobility_storage.py --native-check \
      --output=/tmp/r3-storage
    python contrib/sionna/tools/experiment_bundle.py export \
      --study=/tmp/r3-storage --output=/tmp/r3-bundle
    python contrib/sionna/tools/run_cpu_regressions.py

Den ausgegebenen Indexhash separat aufbewahren; das vollständige Bundle verschieben
und mit `verify --bundle <neuer-pfad> --index-sha256 <externer-hash>` prüfen.
`storage.csv` enthält alle 256 Schritte einen Checkpoint sowie Anfang/Ende.
Zeitmessungen umfassen gepaarte Bewegung und Validierung und sind rein deskriptiv.

R4-Live-Abnahme, aus dem ns-3-Verzeichnis im dokumentierten CPU-Environment:

    ./ns3 build -j 2 ns3_sionna_live_benchmark sionna-test
    python contrib/sionna/tools/benchmark_live_scaling.py --output=/tmp/r4-live
    LIVE_SCALING_RESULTS=/tmp/r4-live python contrib/sionna/tools/run_cpu_regressions.py
    python contrib/sionna/tools/experiment_bundle.py export \
      --study=/tmp/r4-live --output=/tmp/r4-bundle \
      --input=contrib/sionna/examples/ns3_sionna_live_benchmark.cc \
      --input=contrib/sionna/tools/benchmark_live_scaling.py

`--quick --epochs=2` prüft eine kleine Cachepaarung; eigene Samples/Epochen/
Wiederholungen benötigen neue Ordner und sind nicht die feste volle Abnahme.
Server-/Native-Logs und Protokolldaten werden auch bei Fehlern erhalten.
Den ausgegebenen Bundleindexhash extern aufbewahren und die verschobene Kopie
mit `experiment_bundle.py verify` gegen diesen Hash prüfen. Messgrenzen und
Rohdatenschemata stehen im [R4-Vertrag](r4-live-scaling.md).

R5-Physikalische-Alterungsabnahme im vorhandenen CPU-Environment:

    ./ns3 build -j 2 ns3_wifi_sumimo_benchmark sionna-test
    python contrib/sionna/tools/benchmark_physical_aging.py --output=/tmp/r5-study
    PHYSICAL_AGING_RESULTS=/tmp/r5-study python contrib/sionna/tools/run_cpu_regressions.py
    python contrib/sionna/tools/benchmark_physical_aging.py \
      --output=/tmp/r5-study --validate-export
    python contrib/sionna/tools/experiment_bundle.py export \
      --study=/tmp/r5-study --output=/tmp/r5-bundle \
      --input=contrib/sionna/tools/benchmark_physical_aging.py \
      --input=contrib/sionna/examples/ns3_wifi_sumimo_benchmark.cc

Andere Samples/Wiederholungen benötigen neue Ordner und sind keine feste Abnahme.
`--validate-export --binary=<nativer-Pfad>` führt zusätzlich native Paarreplays aus.
Den Bundleindexhash separat behalten und die verschobene Kopie mit `verify` prüfen.
Der [R5-Vertrag](r5-physical-aging.md) erklärt die zwei physikalischen Modelle.

Allgemeinen BER-Vergleich ausführen:

    ./ns3 run ns3_wifi_ber_mapping
    ./ns3 run "ns3_wifi_ber_mapping --reference=contrib/sionna/data/he_mcs0_bcc_32_matlab_r2026a.json"
    ./ns3 run "ns3_wifi_ber_mapping --mapping=EESM --beta=2 --mcs=3 --sinrs=1,10"

PDF neu erzeugen, im Verzeichnis `contrib/sionna`:

    pandoc -f markdown+tex_math_single_backslash doc/mimo-model.md \
      -o ns3sionna_mimo_model.pdf --pdf-engine=xelatex

Ohne Pandoc und XeLaTeX erzeugt `tools/render_model_pdf.py` eine einfache
Ersatzfassung nur mit Matplotlib; Formeln bleiben dort LaTeX-Quelltext.
