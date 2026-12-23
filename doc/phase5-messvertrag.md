# Phase-5-Messvertrag

Vertrag der Phase-5-Werkzeuge für EESM-Kalibrierung, Kanalstudien, Cache und
IPC, begrenzte Speicherung, Live-Skalierung, Provenienz und
Reproduzierbarkeit. Der Text wurde am 19. November 2026 unverändert aus
`ns3sionna_mimo_model.md` übernommen (dort früher Abschnitt 5.19); nur relative
Links wurden an den neuen Speicherort angepasst. Verweise auf andere
Abschnitte beziehen sich auf das [Modelldokument](../ns3sionna_mimo_model.md).
Ergebnisse und Gültigkeitsgrenzen stehen im
[Protokoll](mimo-entwicklung-und-validierung.md#713-phase-5-ergebnisse-und-verbleibende-grenzen).


**Kalibrierung.** `tools/calibrate_eesm.py` verwendet die vom nativen
`ns3_wifi_mimo_awgn_curve` exportierte `TableBasedErrorRateModel`-Kurve und
unabhängige Paketfehlerzählungen mit linearen Post-Processing-SINRs.
`tools/generate_he_link_level_reference.m` erzeugt die MATLAB-R2026a-Referenz
mit idealem Timing und perfekter RX-CSI. Zuerst wird der AWGN-Offset
\(\delta_c\), danach bei festem Offset das EESM-Beta \(\beta_m>0\) durch
binomiale Maximum-Likelihood auf getrennten Trainingsdaten gefittet.
Validierung verwendet zurückgehaltene AWGN-Punkte und andere Kanalrealisationen;
synthetische Quellen, Randoptima und inkompatible PHY-Metadaten werden abgelehnt.
EESM und PER folgen unverändert den Abschnitten 5.6/5.7.

Der Offset gilt ausschließlich bei passendem `HeAwgnCalibrationKey`
(MCS, BCC/LDPC, Bytezahl, NSS, RX-Antennen, Kanalbreite, GI). Sonst bleibt der
ErrorRateModel-Pfad unverändert. Es gibt keine allgemeinen Default-Betas.
R2 installiert den bestehenden Piloten explizit:

    helper.LoadHeCalibrationProfile("contrib/sionna/data/he_mcs0_bcc_32_calibration.json");
    helper.Apply(sionna, txPhyHelper, rxPhyHelper, spectrumModel);
    helper.InstallHeCalibration(rxDevice); // nach Geräteanlage, vor Simulator::Run()

Der Loader prüft Status, Quellenart, PHY-Kontext und den Pilotkurvenhash;
Quellversion und Referenzhash werden unverändert übernommen. Die Installation
prüft den tatsächlichen `TableBasedErrorRateModel` einschließlich Defaultattributen.
32 Byte bedeuten hier eine nicht aggregierte PSDU einschließlich MAC-Header/FCS,
keine Anwendungsnutzlast, S-/A-MPDU- oder zeitbasierte Chunklänge. Inkompatible
Präambel, MCS, Codeart, NSS, RX-Antennen, Breite, GI oder Länge bleiben unverändert.
Der skalare 1x1-Empfang behält seine physikalische PSD; nur HE-SU-Daten werden
aus den 234 Datentönen durch EESM und Offset abgebildet. Empfängereigene
PPDU-Snapshots verfallen nach Empfangsende. Bei skalarer Interferenz gilt
\(\gamma_k^{(j)}=\gamma_k^{(0)}\gamma_{\rm scalar}^{(j)}/\gamma_{\rm scalar}^{(0)}\).
Für Chunkdauer \(\Delta t_j\) und gesamte MPDU-Dauer \(T\) gilt
\(P_{s,j}=P_s(8L,\gamma_{\rm EESM}^{(j)}10^{\delta/10})^{\Delta t_j/T}\).
Damit verändern Symbolpadding und eine Aufteilung bei konstantem SINR die
kalibrierte PSDU-Wahrscheinlichkeit nicht. Header/CCA bleiben unverändert;
`CalibrationApplied` meldet die tatsächlich verwendete Abbildung.

**Kanalstudien.** `tools/benchmark_sumimo.py` und
`tools/benchmark_rt_convergence.py` verwenden feste 2x2-Links in
`simple_room`, 256 FFT-Bins einschließlich DC/Guards, gleiche Gesamtleistung,
MMSE/SVD und MI-Diagnostik. Seeds 42/43/44 bei ns-3 Run 1 werden für
10000/100000/1000000 RT-Samples gepaart; deterministische Wiederholungen
sind keine unabhängigen statistischen Stichproben. Die vorab festgelegten
Vergleichsgrenzen sind: 0,5 dB Verlust, identischer Tonrang, Singularwerte
höchstens 5 % relativ plus 1e-7 absolut, 1 dB Ton-SINR, 0,5 dB MI-SINR
und 0,2 bit/s/Hz MI-Effizienz. Ein Konvergenzbefund verlangt alle ausgewählten
Fall-/Seedpaare. Die genauen Geometrien und Solveroptionen stehen im jeweiligen
`plan.json`; unabhängige NumPy-Referenzen prüfen die native Rechnung.

Der Alterungstest vergleicht frisches/verzögertes gleichleistungs-SVD gegen
denselben Sendekanal, der durch eine unitäre TX-Basisrotation entwickelt wird.
Nullalter und ein statischer Kanal sind Kontrollen. Die Rotation erhält Energie
und Singularwerte; sie ist keine Doppler-/Mobilitätsreferenz. MI-Ergebnisse
belegen keine 2x2-PER- oder Wi-Fi-Durchsatzkalibrierung.

**Cache und IPC.** `tools/benchmark_cache_ipc.py` misst den Produktionscache
und getrennte lokale REQ/REP-Prozesse mit eingefrorenen Protobufs. Synthetisch
vergrößerte Tensoren sind Transportfixtures. Für einen Snapshot gelten
\(B_H=16N_{\mathrm{sc}}N_{\mathrm{rx}}N_{\mathrm{tx}}\) und
\(B_F=4N_{\mathrm{sc}}\) auf der verwendeten Plattform; logische Nutzbytes,
Kapazitäten, glibc-Heapproxy und RSS werden getrennt ausgewiesen.
`SionnaPropagationCache::ResourceLimits` konfiguriert die Grenzen;
`GetStorageStatistics()` liefert aktuelle Belegung und Spitzen.
Gültigkeit ist inklusiv. Abgelaufene inaktive Links werden bereinigt;
bei deaktiviertem Cache wird jede neue vollständig validierte Antwort verwendet,
Wiederaktivierung beginnt kalt. Dimensions-, Batch-, Antwort-, Snapshot- und
Nutzbytegrenzen werden vor CFR-/Cacheallokation geprüft; zukünftige Einträge
werden nicht zur Budgetanpassung verdrängt. Look-ahead-Tiefe ist
`floor(sub_mode/receiver_count)`; Nulltiefe wird vor RT abgelehnt.

Öffentliche CFR-/Frequenzergebnisse bleiben unabhängige Werte. Interne Getter
leihen Einträge nur während des Aufrufs aus; MU-CFRs werden einmal validiert,
nach expliziter Nutzer-ID übernommen und verschoben. Atomare Datenvalidierung
besteht weiterhin; Allokationsfehler bei der Übernahme besitzen keine volle
Rollbackgarantie. Antwortbudgets begrenzen weder Transportpuffer noch RT-/CIR-
Zwischenspeicher oder RSS. Heap-/RSS-Beobachtungen sind keine harte Speicherfreigabe.

`--copy-profile` misst fünf Getter separat. `--workload-sweep` kombiniert
Cache an/aus, 1/16/64-Link-Arbeitsmengen und Tiefen 1/4/16, je drei Prozesspaare.
Bei 64 Tönen und 2x2 sind \(B=4352\) Byte je Snapshot. Ein zyklisches Fenster
\(A=\max(1,L/8)\) ist für D Epochen aktiv; ein Batch trägt D Zukunftssnapshots.
Bei T Epochen werden \(4AT\) Getter aufgerufen, gecacht \(T/D\) RPCs und
ungecacht \(4AT\). Retention muss pro Epoche exakt \(A(D-e\bmod D)\) Snapshots
betragen, ungecacht null; nach finalem Ablauf auch Kapazität null.
Ganze Epochen einschließlich Koeffizientenprüfung werden separat von Getter-/RTT-
Timern gemessen. Transcripte prüfen jeden Request nach Link und Zeit.

**R3: begrenzte Mobilitäts- und Pool-Speicherung (abgeschlossen).**
`--mobility_history_limit H` begrenzt die gemeinsam gespeicherten Positions-/
Geschwindigkeitspaare pro Knoten (Default 1024; 0 oder `collect_history=False`
deaktiviert die Historie). Bei gleicher Zeit werden bestehende Arrays überschrieben;
nach Füllung werden die ältesten zwei Arrays mit `np.copyto` wiederverwendet.
Getter und Historienexport liefern unabhängige Werte; nicht mehr gespeicherte
RandomWalk-Zeitpunkte erzeugen `KeyError`. Direkte Historienarrays sind geliehene,
wiederverwendete Slots. Für N Knoten gilt für die NumPy-Nutzdaten
\(B_{hist} \le 48NH\): zwei float64-Vektoren mit je drei Komponenten.

Look-ahead schreibt keine Zukunftshistorie: `clone_for_prediction()` kopiert nur
veränderlichen Bewegungszustand und lokale RNGs. Pro Empfänger und Epoche werden
Position/Geschwindigkeit explizit gespeichert, unabhängig von H. Mit R Empfängern
und D budgetgeprüften Epochen gilt \(B_{forecast}=48RD\), zusätzlich 48N Byte
Positions-/Geschwindigkeitszustand der Klone. Nach jeder Vorhersage, auch nach
Platzierungs-/CFR-Fehlern, werden die ursprünglichen Knoten, ihre Historien und RNGs
wieder verwendet; das globale NumPy-RNG wird ebenfalls zurückgesetzt.
Bewegung bis zur tatsächlichen Anfragezeit wird vorher wie bisher ausgeführt;
diese Aktualisierung ist keine Transaktion. Python-/RNG-/RT-/CIR-Overhead und RSS
sind nicht in diesen Arraybytes enthalten. `mobility_storage_statistics()` trennt
Historien, vorübergehende Epochen-/Klonzustände und Spitzen.

`SetBatchPoolLimit(bytes)` begrenzt unabhängig von Cachebudgets einen leeren
nativen Stagingvektor (Default 1 MiB; 0 deaktiviert). Ganze Batches durchlaufen
zuerst die bestehenden Budgetprüfungen, dann Datenvalidierung vor Übernahme.
Ein RAII-Lease löscht alle Einträge auch bei Fehlern; nur leere strukturelle
Kapazität wird wiederverwendet. Übergrößen umgehen den Pool, kleinere Grenzen
geben übergroße freie Kapazität sofort frei. `GetPoolStatistics()` trennt Hits,
Misses, echte Reserve-Vergrößerungen, Bypässe und freie Kapazität vom CSI-Cache.
Es werden keine CFR-, Frequenz-, Protobuf- oder Transportpuffer gepoolt;
ungecachte CSI-Belegung bleibt null. Dies ist kein RSS- oder Latenzversprechen.

**R4: instrumentierter Live-Server-/HE-SU-PHY-Pfad (abgeschlossen).**
`tools/benchmark_live_scaling.py` startet je Wiederholung einen frischen
lokalen REQ/REP-Prozessverbund; der Server ruft die produktive
`SionnaEnv.init_simulation_env`-/`compute_cfr`-Implementierung auf.
`examples/ns3_sionna_live_benchmark.cc` sendet echte HE-SU-PPDUs über
SpectrumWifiPhy, Cache und Sionna-Adapter. Alle Rohrequests/-antworten werden
mit Anfrageindex, TX/RX und simulierter Zeit erhalten. Die Abstraktion und
SINR/PER-Rechnung bleiben ausschließlich in ns-3.

Die sechs repräsentativen Formen `(Empfänger,Antennen je Ende,MHz,Tiefe)` sind
`(1,1,20,1)`, `(4,1,20,1)`, `(1,2,40,1)`, `(4,2,40,1)`, `(1,1,20,4)` und
`(4,2,40,4)`: jeweils Cache an/aus und drei frische Prozesse bei 10000 Samples.
Die vierte Form wird zusätzlich bei 100000 Samples gepaart. Seed/Run/Streams
sind 42/1/0–1; LLVM verwendet einen Thread. Vier Epochen mit je zwei PPDUs
beginnen bei 1 ms, Epochenabstand 6 ms und Paketabstand 1 ms. Kohärenzzeit 5 ms,
MCS 0/BCC/800 ns, 256 Byte Nutzdaten beziehungsweise 284 Byte PSDU, offene
räumliche Multiplexierung, isotrope V-Arrays mit 0,5 Lambda und 20 dBm bleiben
fest. Beta 2 ist eine explizite Diagnosegröße, keine zusätzliche Kalibrierung.
Ein vorheriger 0-dBm-Diagnoselauf zeigte frühe Präambelabbrüche in einzelnen
2x2-Fällen; die akzeptierte Messung wird deshalb vorab bei 20 dBm festgelegt
und verlangt erfolgreiche vollständige PHY-Rezeption in jedem Prozess.

Der produktive Helper erweitert den CFR-Bereich um die SpectrumWifiPhy-Guards:
20/40 MHz PHY entsprechen 60/120 MHz und 768/1536 CFR-Bins. Für L Empfänger,
D Zukunftsintervalle und A Antennen je Ende gilt

\[
 B_{\rm CSI}=LDN_{\rm sc}(16A^2+4)\ {\rm Byte}.
\]

Der größte geplante Batch enthält 1671168 logische Byte. Kapazität, struktureller
Stagingpool, Mobilitätsarrays, serialisierte Wirebytes sowie nativer/Server-RSS
bleiben getrennte Größen. `peak_rss_bytes` ist ein Stichprobenmaximum;
`VmHWM` ist das Linux-Prozessmaximum einschließlich Initialisierung und JIT.
Die beiden Prozessmaxima werden nicht als gleichzeitiger Gesamtspeicher addiert.

Native Timer trennen `WifiPhy::Send` (skalare Loss-/Delay-RPCs), den später
geplanten Adapteraufruf (CFR-RPC, MMSE/EESM und MimoRx-Traceausgabe) und
`Simulator::Run`. Servertimer trennen Parsing, produktive Berechnung,
Serialisierung und Send. Servervalidierung/Rohdateien liegen außerhalb dieser
Servertimer; Simulation und Adapter enthalten die beschriebenen Beobachterkosten.
Für n Beobachtungen werden n, Median und empirisches p95 ausgewiesen, jeweils
erste Kanalrechnung und Folgerechnungen getrennt. Ohne Folgerechnung existiert kein
warmer Messwert (JSON `null`); drei gleiche Seeds sind Zeitwiederholungen, keine unabhängigen
Kanäle. Für simulierte Dauer T_sim und gemessene Laufzeit T_wall wird zusätzlich
T_sim/T_wall angegeben. Unsynchronisierte Prozessuhren werden nicht subtrahiert.
Alle Latenz-/RSS-Werte bleiben deskriptive instrumentierte CPU-Beobachtungen.

Vier Produktionsgetter je Empfänger und PPDU erzeugen ungecacht vier RPCs;
ein gecachter P2MP-Batch bedient dagegen die ganze Gruppe, Look-ahead auch
künftige Intervalle. Abnahme prüft jeden RPC nach Identität/Zeit sowie jede
Antwort nach Gültigkeit, Shape, Frequenzgitter, Normierung und Endlichkeit.
Statische Cachepaare vergleichen tatsächliche native PHY-Metriken und initiale
Roh-CFRs mit rtol 1e-4/atol 1e-7. Ungecachte CSI-Belegung muss überall null sein,
Poolkapazität höchstens 1 MiB. Das experimentlokale REP-Frontend verändert den
Produktionsserver nicht; automatische MAC-/MU-Steuerung, Doppler und GPU
bleiben außerhalb dieser Abnahme. Details stehen im
[R4-Vertrag](r4-live-scaling.md).

**Provenienz.** Neue Läufe schreiben `run.json` (`ns3sionna.run`, Version 1)
mit Konfiguration, Quellen-/Eingangs-/Artefakthashes, tatsächlichem Backend,
Hardware/Build/Paketen, Befehlen und atomarem Status `incomplete`, `failed`
oder `success`; wissenschaftliche Abnahme steht separat unter `validation`.
Nichtleere Ausgabeordner bleiben geschützt; Resume wird nicht angeboten.
UTF-8-Text besitzt zusätzlich einen versionierten CRLF→LF-Digest, Binärdaten
bleiben rohbytegeprüft. Historische Exporte und Messzeitpunkt-Quellhashes werden
nicht umgeschrieben; ohne Sidecar ist ihr Ausführungsstatus unbekannt.
Fehlerlogs und verfügbare Prozessausgaben bleiben erhalten. Details des Formats
stehen in [doc/provenance-cpu-increment.md](provenance-cpu-increment.md).

**R1: native Reproduzierbarkeit (abgeschlossen).** Der feste Umfang umfasst
Seed/Run/Random-Streams, vollständige portable Studienbundles und leichte
Lock-/Systemprüfungen im bestehenden Conda-CPU-Environment. Abnahme: ein
verschobenes Bundle verifiziert und reproduziert einen kleinen RT-/Native-Fall;
Seedwiederholung und die etablierten CPU-Regressionen bestehen. Container/Docker,
Resume, neue Studien und GPU-Abnahme gehören nicht dazu; R2 bleibt geschlossen.

`SionnaHelper::AssignStreams(s)` reserviert RT-ID $s$ und Mobilitäts-ID $s+1$
(Default 0/1, Rückgabewert 2). Andere ns-3-Zufallsobjekte benötigen disjunkte IDs.
`SimInitMessage.randomness` überträgt Mappingversion 1, tatsächlichen ns-3-Seed,
Run und beide IDs. Für Domäne $q$ (`rt` oder `mobility`) gilt

\[
 D_q=\operatorname{SHA256}(\operatorname{ASCII}(
 \texttt{ns3sionna-rng-v1:seed:run:stream:q})),\qquad
 s_q=\operatorname{uint32be}(D_q[0:4]).
\]

Alle Zahlen sind dezimal, ohne Leerzeichen/Endzeile. RT bei Run 1/Stream 0
verwendet direkt den ns-3-Seed: 42/43/44 bleiben erhalten. Beide PathSolver-Pfade
verwenden $s_{rt}$; jeder Mobilitätsknoten verwendet
`SeedSequence([s_mobility,node_id,0x51A0])`. Ziehungen anderer Knoten/RT verändern
diesen Generator nicht. Das emuliert keine ns-3-Zufallsfolge und beweist keine
statistische Unabhängigkeit. Wiederholte gleiche Tupel sind gepaarte Wiederholungen.
Ohne neue Felder bleibt der Legacyvertrag (Version 0) erhalten; unbekannte
Versionen/ungültige Tupel scheitern. Sidecars erfassen Tupel und effektive Seeds.

`experiment_bundle.py` kopiert Konfigurationen, notwendige Szenen-/Mesh-/Material-
und Laufinputs sowie Ergebnisse/Logs unverändert. Der externe
[Artefaktkatalog](https://github.com/tkn-tub/ns3sionna/blob/v2.0.0/experiments/r1/catalog.json) hält den vertrauenswürdigen Indexhash
und relative lokale Zugriffspfade; ein gehosteter Download wird nicht behauptet.
Verifikation prüft das vollständige Inventar, relative Pfade, Referenzabschluss
und Rohbinär-/LF-Texthashes. Historische Messzeitpunkt-Quellhashes bleiben erhalten;
fehlende Ausführungsprovenienz bleibt unbekannt. Reproduktion schreibt neue
Ausführungs-/Validierungsnachweise außerhalb des unveränderten Bundles.
Native Metriken werden mit rtol $10^{-4}$ und atol $10^{-7}$ verglichen;
Rang, Tonindex und Frequenz sind exakt. Laufzeit und maschinenübergreifende
Bytegleichheit gehören nicht zur numerischen Abnahme. `--mode rt` rechnet frisch,
`--mode frozen` analysiert den gespeicherten Kanal. 10000 Samples sind ein
Reproduktionsprüfsatz, kein Konvergenznachweis.

`check_cpu_environment.py --strict` prüft Python 3.12.12, pip 26.0.1, alle
55 bestehenden Paketpins, `pip check`, Compiler/CMake/Protobuf/ZMQ/LLVM, aktuelle
Bindings und tatsächliche LLVM-Ausführung. Systemversionen sind dokumentiert,
nicht hermetisch gesperrt. Befehle und Format stehen im
[nativen Vertrag](provenance-cpu-increment.md).
