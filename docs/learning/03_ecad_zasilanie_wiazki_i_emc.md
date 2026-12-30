# Moduł 3: Elektronika Produkcyjna (ECAD), Zasilanie Napędów, Derating, Wiązki i EMC/RF

Mając podstawy elektroniki (prawo Ohma, dzielniki napięcia, działanie tranzystora czy mikrokontrolera), największy przeskok między prototypem na płytce stykowej a produktem komercyjnym dotyczy **architektury zasilania stanów przejściowych**, **deratingu komponentów**, **integralności sygnałów (SI/EMC)** oraz **niezawodności okablowania w ruchu**. Wszystkie te koncepty są bezpośrednio zamodelowane w Stage 4 naszej fabryki.

---

## 1. Architektura Zasilania `24V -> 5V -> 3.3V` i Fizyka Hamowania Regeneracyjnego

Spójrz na sekcję `electrical_architecture` w [`products/pan_tilt_v01/spec/icd.yaml`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/spec/icd.yaml#L142-L240) oraz generator schematu [`factory/ecad_checks/sch_builder.py`](file:///Users/michalklos/Projects/ai/physical-factory/factory/ecad_checks/sch_builder.py):

```mermaid
flowchart LR
    EXT["Zasilacz / Magistrala 24V DC"] --> TVS["Dioda TVS SMBJ24A + Kondensatory Bulk + Shunt R1 (INA226)"]
    TVS --> V24["Szyna VBUS_24V (21.6..26.4 V, clamp <= 28.0 V)"]
    V24 --> DRV1["DRV8316 #1 (Pan 3-Phase FOC, 25 kHz)"]
    V24 --> DRV2["DRV8316 #2 (Tilt 3-Phase FOC, 25 kHz)"]
    V24 --> BUCK["LMR33630 (Przetwornica Synchroniczna Buck -> VAUX_5V)"]
    BUCK --> LDO["TLV75533 (Niskoszumny LDO -> VLOGIC_3V3)"]
    LDO --> MCU["ESP32-S3-WROOM-1 + SN65HVD230 (CAN) + AS5048A (SPI) + INA226/TMP117 (I2C)"]
```

### Dlaczego wybrano dwa stopnie konwersji (`Buck 24V->5V` + `LDO 5V->3.3V`), a nie jeden?
1. **Sprawność cieplna**: Gdybyś obniżył napięcie z `24 V` bezpośrednio na `3.3 V` stabilizatorem liniowym (LDO) przy poborze prądu `0.35 A` przez `ESP32-S3` z włączonym Wi-Fi, moc tracona w stabilizatorze wyniosłaby:

$$
P_{\text{loss}} = (24.0\text{ V} - 3.3\text{ V}) \cdot 0.35\text{ A} = 7.25\text{ W!}
$$

Układ spaliłby się w kilka sekund. Przetwornica impulsowa *Synchronous Buck* (`LMR33630`) obniża `24 V -> 5 V` ze sprawnością ~92% (wydzielając ułamek wata ciepła).
2. **Czystość szumu (PSRR)**: Przetwornica impulsowa ma na wyjściu tętnienia przełączania (*switching ripple*). Drugi stopień w postaci małego stabilizatora liniowego LDO (`TLV75533`, spadek tylko $5.0 - 3.3 = 1.7\text{ V} \implies 0.6\text{ W}$) odfiltrowuje szum impulsowy, zapewniając czystą szynę `3.3 V` dla przetworników ADC prądu fazowego, czujników magnetycznych `AS5048A` i radia 2.4 GHz.

### Dlaczego silnik BLDC na szynie `24 V` potrafi wygenerować `45 V` i zabić elektronikę?
To klasyczna pułapka początkujących twórców robotów:
- Układ TI `DRV8316` ma w nocie katalogowej maksymalne zalecane napięcie pracy $35\text{ V}$ oraz absolutne maksimum zniszczeniowe (**Abs-Max**) $40\text{ V}$.
- Myślisz: *„Zasilam z zasilacza 24 V, mam aż 16 V zapasu!"*
- **Co dzieje się naprawdę:** Kiedy gimbal szybko obraca masę `0.5 kg` i regulator PID gwałtownie hamuje przed punktem docelowym, silnik BLDC przechodzi w pracę **generatorową (hamowanie regeneracyjne)**. Większość zasilaczy impulsowych AC/DC ma na wyjściu diodę prostowniczą i **nie potrafi przyjąć prądu wstecznego**! Cała energia kinetyczna hamowanego członu ładuje więc pojemność kondensatorów szyny $C_{\text{bus}}$:

$$
\Delta E_{\text{kin}} = \frac{1}{2} J \omega^2 \longrightarrow \frac{1}{2} C_{\text{bus}} \left(V_{\text{peak}}^2 - V_{\text{nom}}^2\right) \implies V_{\text{peak}} = \sqrt{V_{\text{nom}}^2 + \frac{J\omega^2}{C_{\text{bus}}}}
$$

Przy małej pojemności na PCB napięcie `VBUS_24V` w ciągu milisekund podskakuje powyżej `40 V` i przebija wszystkie układy na szynie! Dlatego w `spec/icd.yaml` jawnie wymagamy `transient_clamp_max_v: 28.0` oraz diody tłumiącej przepięcia **TVS (`SMBJ24A`)** i pojemności buforowej `bulk`, a przy większych energiach kinetycznych (np. duże ramię robota lub ciężki wózek) stosuje się aktywny **układ rezystora hamowania (Braking Chopper)** załączany komparatorem przy np. `27 V`.

---

## 2. Matematyka Deratingu Komponentów (`SC-03`, `R-03`)

W elektronice produkcyjnej (przemysłowej, motoryzacyjnej, lotniczej — standardy IPC / ECSS / MIL-HDBK-217) obowiązuje zasada **Deratingu**: nigdy nie obciążamy elementu do jego granicy katalogowej. W [`factory/ecad_checks/verify.py`](file:///Users/michalklos/Projects/ai/physical-factory/factory/ecad_checks/verify.py#L78-L176) Stage 4 egzekwuje politykę z `spec/icd.yaml`:

- **Marża napięciowa $\ge 30\%$**: $V_{\text{rail,clamp}} \le 0.70 \cdot V_{\max}$
  - Przykład: dla szyny `VBUS_24V` z clampem `28.0 V` każdy kondensator i układ scalony na tej szynie musi mieć $V_{\max} \ge \frac{28.0}{0.70} = 40.0\text{ V}$ (dlatego kondensator `25 V` czy nawet `35 V` powoduje natychmiastowy `FAIL` w Stage 4!).
  - *Dodatkowa wiedza produkcyjna o kondensatorach MLCC:* Ceramiczne kondensatory klasy II (`X5R`/`X7R`) tracą nawet **50–80% swojej rzeczywistej pojemności** przy przyłożeniu napięcia stałego bliskiego ich napięciu znamionowemu (*DC-bias effect*)! Kondensator `10 µF / 25 V` w obudowie 0805 podłączony do `24 V` ma w rzeczywistości zaledwie `~2 µF`! Dlatego na szynie `24 V` stosuje się kondensatory na **`50 V`**.
- **Marża prądowa i mocowa $\ge 25\%$**: $I_{\text{load}} \le 0.75 \cdot I_{\max}$ oraz $P_{\text{load}} \le 0.75 \cdot P_{\max}$.
  - Zobacz linię 151 w [`ecad_checks/verify.py`](file:///Users/michalklos/Projects/ai/physical-factory/factory/ecad_checks/verify.py#L150-L153):
    ```python
    is_series_bus_part = rail_id == "VBUS_24V" and load_i >= 0.5
    effective_i = max(load_i, sim_peak_bus_a if is_series_bus_part else 0.0)
    ```
    To jest kwintesencja **sprzężenia międzydomenowego (Co-Design)**: jeśli w Stage 3 zwiększysz masę kamery w `icd.yaml`, symulacja `MuJoCo` wyliczy wyższy prąd szczytowy `peak_vbus_current_a` w `actuator_sizing.json`, a Stage 4 automatycznie sprawdzi, czy rezystor pomiarowy `R1` i elementy szeregowe na PCB nadal spełniają 25% marży prądowej!

---

## 3. Dlaczego „0 błędów ERC i DRC w KiCad" daje fałszywe poczucie bezpieczeństwa? (`R-03`)

Narzędzia `kicad-cli sch erc` (Electrical Rules Check) oraz `kicad-cli pcb drc` (Design Rules Check) sprawdzają wyłącznie **lokalną składnię geometryczną i elektryczną**:
- **ERC** sprawdzi, czy pin wejściowy wisi w powietrzu albo czy zwarłeś wyjście z masą.
- **DRC** sprawdzi, czy dwie ścieżki miedzi nie leżą bliżej siebie niż `0.15 mm` (reguły fabrykacji JLCPCB/PCBWay) i czy wszystkie połączenia z listy sieci (`netlist`) zostały wytrasowane.

**Czego ERC i DRC NIE widzą w ogóle?**
1. Że podłączyłeś `PAN_PWM_A` do `GPIO 5` zamiast `GPIO 4` (z punktu widzenia KiCada oba piny to poprawne GPIO mikrokontrolera, ale firmware wygenerowany z `icd.yaml` będzie sterował niewłaściwą fazą silnika!).
2. Że wstawiłeś kondensator `16 V` na szynę `24 V`.
3. Że ścieżka o szerokości `0.2 mm` prowadzi `4 A` prądu silnika i wyparuje jak bezpiecznik topikowy.

Dlatego Stage 4 łączy `kicad-cli` z **weryfikacją semantyczną w Pythonie**: parsuje wyeksportowany plik XML [`netlist.xml`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/artifacts/ecad/netlist.xml) w funkcji `diff_netlist_against_icd` i weryfikuje każdy z 29 pinów układu `U1` (`ESP32-S3`) przeciwko `spec/icd.yaml`!

---

## 4. Inżynieria Wiązek Kablowych (`WireViz` i Hollow-Shaft Routing)

W prawdziwych robotach **ponad 50% awarii polowych to awarie okablowania i złączy**, a nie krzemu czy aluminium! Otwórz [`products/pan_tilt_v01/ecad/harnesses/pan_tilt_harness.yml`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/ecad/harnesses/pan_tilt_harness.yml).

Co warto z niego zrozumieć:
1. **Skala AWG (American Wire Gauge)**: Im **mniejszy** numer AWG, tym **grubszy** przewód i większa obciążalność prądowa (zobacz tabelę `AWG_AMPACITY_A` w [`ecad_checks/verify.py`](file:///Users/michalklos/Projects/ai/physical-factory/factory/ecad_checks/verify.py#L22-L31)):
   - `18 AWG` ($\approx 0.82\text{ mm}^2$, do `14 A`) — główny kabel zasilający `W_UMBILICAL` (`24 V`).
   - `20 AWG` ($\approx 0.52\text{ mm}^2$, do `11 A`) — 3-fazowe przewody silników `W_PAN_MOT`, `W_TILT_MOT` w izolacji silikonowej wysokiej giętkości (*High-Flex Silicone*).
   - `26 AWG` ($\approx 0.13\text{ mm}^2$, do `2.2 A`) — sygnałowe wiązki `SPI` enkoderów `AS5048A`.
2. **Prowadzenie kabli przez drążony wał (`Hollow Shaft` + `Service Loop`)**:
   - Wiązki `W_TILT_MOT` i `W_TILT_ENC` przechodzą z nieruchomej bazy przez otwór `Ø24 mm` w osi obrotu Pan (`harness_service_loop` w `icd.yaml`) do ruchomego jarzma.
   - Dlaczego oś Pan ma twardy limit ruchu `-170 deg .. +170 deg` (zamiast pełnego ciągłego obrotu $360^\circ \times \infty$)? Ponieważ bez pierścienia ślizgowego (*slip ring*) wielokrotny obrót w jedną stronę ukręciłby wiązkę kablową! Dodatkowo kabel musi mieć zapas długości (*service loop*), aby skręcanie $\pm 170^\circ$ rozkładało się na długim odcinku wzdłuż osi $Z$, a nie szarpało za złącze `JST-GH`!
3. **Ekranowanie (`shield: true`)**: W tym samym kanale `Ø24 mm` biegną trzy przewody fazowe silnika przełączane napięciem `24 V` z częstotliwością `25 kHz` (strome zbocza $dV/dt$) tuż obok zegara `4 MHz SPI` enkodera `AS5048A` (`3.3 V`). Bez ekranu podłączonego do masy po stronie kontrolera oraz kontroli parzystości i błędów CRC na SPI, przesłuchy pojemnościowe zafałszowałyby odczyt kąta!

---

## 5. Czego AI nie zrobi dobrze za Ciebie: Zasady PCB Layout dla Mocy i RF (`R-07`)

W `factory-spec.yaml` zapisano żelazną regułę: **`commit_pcb_layout_for_high_current_or_rf_nets` wymaga jawnego zatwierdzenia przez człowieka**. Kiedy otworzysz `KiCad PCB Editor`, aby zaprojektować produkcyjną płytkę kontrolera, musisz pilnować 4 praw fizyki elektromagnetycznej:

### 1. Minimalizacja „gorących pętli" prądowych (*High $di/dt$ Hot Loops*)
Przy każdym układzie `DRV8316` oraz przetwornicy `LMR33630` prąd impulsowy płynie z lokalnego kondensatora odsprzęgającego ceramicznego (np. `10 µF / 50 V X7R` + `100 nF / 50 V`) do pinu `VM` i wraca pinem `PGND` do dolnej okładki tego samego kondensatora. Powierzchnia geometryczna tej pętli decyduje o **indukcyjności pasożytniczej $L_{\text{loop}}$**. Przy szybkim wyłączaniu tranzystora MOSFET powstaje szpilka napięcia $V_{\text{spike}} = L_{\text{loop}} \frac{di}{dt}$. Kondensatory ceramiczne muszą leżeć **1–2 mm od pinów `VM`/`PGND` na tej samej warstwie PCB**, bez przelotek po drodze!

### 2. Ciągła płaszczyzna masy (4-warstwowy stackup PCB)
Do sterownika napędów BLDC + Wi-Fi nie oszczędzaj 2 dolarów na płytce 2-warstwowej — stosuj **4 warstwy (`Signal/Power` – `Solid GND` – `Power/Signal` – `Signal/GND`)**:
- Warstwa 2 pod elementami powinna być **litą, nieprzeciętą płaszczyzną masy (`GND`)**.
- Przy `25 kHz / 4 MHz / 2.4 GHz` prąd powrotny w płaszczyźnie masy nie płynie „najkrótszą drogą po linii prostej", lecz **dokładnie pod ścieżką sygnałową** (droga najmniejszej impedancji / indukcyjności). Przecięcie płaszczyzny masy szczeliną pod liniami `SPI` zmusza prąd powrotny do wielkiej pętli dookoła szczeliny, tworząc antenę nadawczą EMI!

### 3. Połączenie Kelvina (4-przewodowe) na rezystorze pomiarowym `R1` (`INA226`)
Rezystor bocznikowy (*shunt*) ma rezystancję rzędu `10–20 mΩ`. Zwykły kawałek ścieżki miedzianej ma porównywalną rezystancję kilku miliomów! Ścieżki pomiarowe `IN+` i `IN-` do układu `INA226` musisz wyprowadzić jako cienką parę różnicową **bezpośrednio z wewnętrznych krawędzi padów rezystora `R1`**, oddzielnie od grubych wylewek prądowych `24 V`.

### 4. Strefa ochronna anteny `ESP32-S3` (`pcb_rf_antenna_keepout`)
Antena PCB modułu `ESP32-S3-WROOM-1` musi wystawać poza krawędź wylewek miedzi na wszystkich 4 warstwach (strefa `keepout` bez miedzi, ścieżek i przelotek), a w odległości określonej w `spec/icd.yaml` (`pcb_rf_antenna_keepout`) nie mogą znajdować się metalowe śruby ani aluminiowe ścianki obudowy (dlatego w decyzji `P1-01` obudowę `base_housing` zaprojektowano z przepuszczalnego dla fal radiowych tworzywa `PETG-GF`, a nie z aluminium 6061!).

---

## Pytania kontrolne po Module 3
1. Oblicz minimalne znamionowe napięcie `V_max` komponentu w BOM dla szyny `VAUX_5V` (`transient_clamp_max_v: 5.5 V`) przy polityce `min_voltage_margin_pct: 30.0%`.
2. Dlaczego na końcach magistrali fizycznej `CAN 2.0B` (`CAN_H` / `CAN_L`) muszą znajdować się dwa rezystory terminujące po **`120 Ω`** (dające `60 Ω` widziane przez transceiver `SN65HVD230`) i co się dzieje na oscyloskopie, gdy o nich zapomnisz?
3. Jak Stage 2 sprawdza, czy wyeksportowana z KiCada płytka `artifacts/ecad/pcb.step` fizycznie mieści się wewnątrz wydrukowanej obudowy `base_housing.step` i nie zahacza o kołki dystansowe? *(Sprawdź końcówkę pliku `factory/mcad_checks/verify.py`).*
