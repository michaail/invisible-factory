# Moduł 6: Podręcznik Głównego Inżyniera — Anty-Vibecoding, Audyt Kodu i Droga do Produkcji

To jest najważniejszy dokument w całym zestawie materiałów.

Modele LLM świetnie generują spójnie wyglądający kod, testy jednostkowe i zielone raporty CI. W czystym oprogramowaniu webowym przeoczenie szczegółu kończy się wyjątkiem w logach i szybkim hotfixem. W produkcie cyber-fizycznym **fizyka jest bezlitosnym audytorem**: nie obchodzi jej, że wszystkie 6 etapów `factory verify` świeci się na zielono.

Poniżej znajdziesz **10 całkowicie realnych uproszczeń i pułapek zidentyfikowanych bezpośrednio w obecnym kodzie tego repozytorium (`v0.1–v0.3`)**. Zrozumienie każdego z tych 10 punktów sprawi, że przestaniesz być „zatwierdzaczem promptów", a staniesz się świadomym architektem prowadzącym ten projekt do realnej wartości produkcyjnej.

---

## Część I: 10 Realnych Pułapek w Obecnym Kodzie (Studium Przypadku)

### 1. Pułapka MTU na Magistrali CAN 2.0B: `8 bajtów` vs. `~55 bajtów Protobuf`
- **Gdzie w kodzie:** [`products/pan_tilt_v01/firmware/hal/esp32s3/hal_drivers.c`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/firmware/hal/esp32s3/hal_drivers.c#L150-L170)
- **Co robi obecny kod:**
  ```c
  uint8_t wire_buf[128];
  size_t encoded_len = telemetry_wire_encode_frame(frame, wire_buf, sizeof(wire_buf));
  #ifdef ESP_PLATFORM
      if (encoded_len > 0U && encoded_len <= 8U) {
          twai_message_t tx_msg = { .identifier = BUS_CAN0_PAN_TILT_NODE_ADDR, ... };
          twai_transmit(&tx_msg, 0);
      }
  #endif
  ```
- **Dlaczego CI jest zielone, a sprzęt na stole milczy:**
  W Stage 5 i Stage 6 testujemy `telemetry_wire_encode_frame` w buforze 128-bajtowym w pamięci RAM oraz po HTTP/WebSocket, gdzie ramka `TelemetryFrame` (~45–60 bajtów) przechodzi bez problemu. Jednak kontroler **`TWAI` w `ESP32-S3` obsługuje wyłącznie klasyczny standard `CAN 2.0B`**, w którym pole danych (`DLC`) ma twardy limit **maksymalnie 8 bajtów** (`ESP32-S3` sprzętowo nie wspiera 64-bajtowego `CAN-FD`!). Ponieważ normalna ramka telemetrii ma >40 bajtów, warunek `encoded_len <= 8U` **odrzuci po cichu 100% ramek na fizycznej magistrali CAN!** Podobnie `esp32s3_hal_poll_can_command` czyta pojedynczą 8-bajtową ramkę CAN, w której nie zmieści się pełny `CommandFrame`.
- **Jak zaprojektować to produkcyjnie:**
  Rozdziel transporty zgodnie z ich naturą fizyczną:
  1. Na `CAN 2.0B` stosuj **kompaktowe 8-bajtowe ramki stałopozycyjne (styl CANopen PDO / MIT Cheetah motor protocol)** — np. `ID 0x100`: `int16 pan_cdeg`, `int16 tilt_cdeg`, `uint16 max_tau_mnm`, `uint8 mode_flags`, `uint8 crc8` (dokładnie 8 bajtów w 1 ramce bez narzutu tagów Protobuf!), albo zaimplementuj protokół segmentacji wieloramkowej **ISO-TP (ISO 15765-2)** / **Cyphal (UAVCAN)**.
  2. Pełne ramki `Protobuf` (`TelemetryFrame` / `CommandFrame` z klatkowaniem `COBS` + `CRC16`) przesyłaj po `USB-CDC` lub `Wi-Fi WebSocket` do chmury `FastAPI` / `Viser`!

---

### 2. Pułapka Czasu Rzeczywistego: `vTaskDelay(pdMS_TO_TICKS(1))` w FreeRTOS
- **Gdzie w kodzie:** [`products/pan_tilt_v01/firmware/hal/esp32s3/app_main.c`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/firmware/hal/esp32s3/app_main.c#L35-L78)
- **Dlaczego to nie zadziała deterministycznie przy 1000 Hz:**
  1. Domyślna częstotliwość zegara systemowego FreeRTOS w ESP-IDF (`CONFIG_FREERTOS_HZ`) wynosi **`100 Hz` (1 tick = 10 ms)**! Przy `100 Hz` makro `pdMS_TO_TICKS(1)` oblicza `(1 * 100) / 1000 = 0`! Wywołanie `vTaskDelay(0)` nie czeka ani mikrosekundy — pętla kręci się z nieskończoną prędkością, błędnie zakładając `in.dt_s = 0.001f`, i zagładza wątek `IDLE`, wyzwalając reset **Task Watchdog Timer (TWDT)**!
  2. Nawet po przestawieniu `CONFIG_FREERTOS_HZ=1000`, funkcja `vTaskDelay(1)` usypia wątek na *1 tick od momentu zakończenia obliczeń* (czyli okres pływa: `czas_SPI_I2C + 1 ms` + jitter planisty Wi-Fi!).
- **Jak zaprojektować to produkcyjnie:**
  - Przypnij pętlę sterowania (`xTaskCreatePinnedToCore`) na dedykowany **Core 1** `ESP32-S3` (zostawiając stos Wi-Fi/TCP na **Core 0**).
  - Wyzwalaj takt 1000 Hz ze sprzętowego timera **`esp_timer` / `GPTimer` ISR** powiadamiającego zadanie przez `vTaskNotifyGiveFromISR` (lub minimum `xTaskDelayUntil`) oraz mierz rzeczywiste `dt` przez licznik mikrosekund `esp_timer_get_time()`.
  - Szybką pętlę prądową FOC (`25 kHz` = co `40 µs`) uruchamiaj bezpośrednio w przerwaniu `IRAM_ATTR` zsynchronizowanym ze środkiem impulsu `MCPWM` i DMA przetwornika ADC, a wolny odczyt temperatury `TMP117` po `I2C` oddeleguj do osobnego wątku tła `10 Hz` (transakcja I2C przy 400 kHz trwa ~100–150 µs i nie powinna blokować pętli 1 kHz!).

---

### 3. Zaślepione Peryferia Sprzętowe w `hal_drivers.c`
- **Gdzie w kodzie:** [`products/pan_tilt_v01/firmware/hal/esp32s3/hal_drivers.c`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/firmware/hal/esp32s3/hal_drivers.c#L112-L137)
- **Co trzeba zauważyć podczas code review:**
  Funkcja `esp32s3_hal_read_sensors` inicjalizuje magistrale w `init_all`, ale w odczycie zwraca jeszcze stałe wartości zastępcze (`24.0 V`, `30.0 °C`, kąt `0`), a `esp32s3_hal_apply_torques` przełącza wyłącznie piny `SAFETY_ENABLE` i `NSLEEP`, ignorując wartości `pan_nm` i `tilt_nm` (`(void)pan_nm;`). Stage 5 przechodzi, ponieważ kompiluje `hal_drivers.c` na hoście bez flagi `-DESP_PLATFORM` (sprawdzając jedynie zgodność nazw makr `PIN_*` z `icd_pins.h`), a SiL w Stage 6 używa `host_mock/sil_bridge.c`!
- **Wniosek anty-vibecodingowy:** Zawsze sprawdzaj wnętrze bloków `#ifdef ESP_PLATFORM` przed fizycznym podłączeniem płytki. Do wyjścia z fazy prototypowej potrzebna jest pełna implementacja transakcji `spi_device_polling_transmit` (`AS5048A`), rejestrów `INA226`/`TMP117` po `I2C` oraz generatora 3-fazowego SVPWM na timerach `driver/mcpwm_prelude.h` (lub pętli SimpleFOC / ESP-IDF Motor Control).

---

### 4. Pułapka MES / FEA (`pan_yoke_stall.inp`): Skąd wzięło się `SF = 197` i `119`?
- **Gdzie w kodzie:** [`factory/sim/dynamics_and_fea.py`](file:///Users/michalklos/Projects/ai/physical-factory/factory/sim/dynamics_and_fea.py#L285-L495) oraz [`pan_yoke_stall.inp`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/artifacts/fea/pan_yoke_stall.inp)
- **Trzy powody, dla których obecne FEA zawyża współczynnik bezpieczeństwa:**
  1. **Elementy liniowe 1. rzędu `C3D4` (*Shear & Volumetric Locking*)**: Czworościan 4-węzłowy ma wewnątrz **stałe odkształcenie (Constant Strain Tetrahedron)** — jego krawędzie nie potrafią się wygiąć w łuk! Przy zginaniu cienkiej ścianki (`4–5 mm`) elementy `C3D4` zachowują się wielokrotnie sztywniej niż prawdziwe aluminium, drastycznie zaniżając ugięcie i naprężenia.
  2. **Zbyt rzadka siatka (`mesh_min=4.5, mesh_max=8.5 mm`)**: Na ściance o grubości `5 mm` przypada zaledwie **jeden element na grubość** (minimum inżynierskie dla zginania to 3 elementy kwadratowe lub 4–6 liniowych!), a otwory montażowe `Ø3.4 mm` pod śruby M3 nie mają zagęszczonej siatki, przez co solver nie widzi lokalnego spiętrzenia naprężeń wokół karbu ($K_t \approx 2.5\text{–}3.0$).
  3. **Uproszczone warunki brzegowe (`_yoke_bcs`)**: Zamiast podparcia tylko w 4 otworach pod śruby M3 na obwodzie `BCD 46 mm` i nacisku łożyska w otworze `Ø16 mm` (rozkład cosinusoidalny docisku wałka), kod utwierdza całą dolną płaszczyznę $Z \le \min Z + 1\text{ mm}$ i dzieli siłę równo na wszystkie górne węzły ramion.
- **Jak podnieść FEA do klasy produkcyjnej:**
  - W `Gmsh` włącz elementy 2. rzędu (`gmsh.option.setNumber("Mesh.ElementOrder", 2)` → 10-węzłowe czworościany **`C3D10`** w CalculiX, `etype == 11`).
  - Zagęść siatkę lokalnie wokół otworów i zaokrągleń (`mesh_max <= 1.5..2.0 mm`) i wykonaj **test zbieżności siatki** (zagęszczaj siatkę, aż maksymalne naprężenie poza punktowymi osobliwościami przestanie zmieniać się o więcej niż 5%).
  - Odbieraj stopnie swobody dokładnie na cylindrycznych powierzchniach otworów śrubowych, a nie na całej stopie detalu.

---

### 5. Pułapka Schematu KiCad: Wszystkie piny jako `passive` i brak drobnicy aplikacyjnej IC
- **Gdzie w kodzie:** [`factory/ecad_checks/sch_builder.py`](file:///Users/michalklos/Projects/ai/physical-factory/factory/ecad_checks/sch_builder.py#L24-L135)
- **Co robi obecny generator:**
  Generuje poprawny składniowo plik S-expression `.kicad_sch`, w którym każdy pin każdego układu ma typ elektryczny `passive`, każdy pin dostaje krótki odcinek drutu z etykietą sieci (*net-label stubs*), a pole `Footprint` ma wartość tymczasową `Package_Custom:...`.
- **Dlaczego to ważne:**
  Ustawienie wszystkich pinów jako `passive` wyłącza wbudowaną w KiCad macierz konfliktu pinów ERC (np. KiCad nie ostrzeże, gdyby dwa wyjścia cyfrowe `output` zostały zwarte razem albo gdyby pin zasilania `power_in` nie był podłączony do źródła `power_out` / `PWR_FLAG`). Ponadto do wysłania płytki do fabryki PCBA (`JLCPCB` / `Eurocircuits`) schemat wymaga:
  - pełnych obwodów aplikacyjnych z not katalogowych: cewki mocy, kondensatora bootstrap `CB` i dzielnika sprzężenia zwrotnego `FB` przy `LMR33630`; kondensatora pompy ładunkowej `CPL-CPH` i `VREG` przy `DRV8316`; rezystorów podciągających `4.7 kΩ` na `I2C`; rezystora terminującego `120 Ω` na `CAN_H/CAN_L`; układu auto-resetu/bootowania `EN`/`GPIO0` oraz ochrony ESD (`USBLC6-2SC6`) na porcie `USB-C`,
  - przypisania prawdziwych footprintów IPC (np. `Package_DFN_QFN:VQFN-40-1EP_5x5mm_P0.4mm` z padem termicznym `EPAD` pod spodem układu `DRV8316` połączonym przelotkami termicznymi z wylewką masy!).

---

### 6. Pułapka Kwantyzacji Enkodera, Szumu Prędkości i Dynamiki Elektrycznej w Pętli Sterowania
- **Gdzie w kodzie:** [`pan_tilt_controller.c`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/firmware/src/pan_tilt_controller.c) oraz [`mjcf_compiler.py`](file:///Users/michalklos/Projects/ai/physical-factory/factory/sim/mjcf_compiler.py)
- **Co różni symulację od fizycznego napędu:**
  1. W `MuJoCo` `data.qvel` jest matematycznie gładką, bezszumną prędkością. Na sprzęcie prędkość wyliczasz z różnicy kolejnych odczytów 14-bitowego enkodera `AS5048A` ($\Delta\theta_{\min} = \frac{360^\circ}{16384} \approx 0.022^\circ$). Przy próbkowaniu `1000 Hz` przeskoczenie choćby **jednego bitu (1 LSB)** daje skok surowej pochodnej $\frac{0.022^\circ}{0.001\text{ s}} = 22^\circ/\text{s}$ (a szum magnetyczny to zwykle 2–4 LSB, czyli szpilki $\pm 60^\circ/\text{s}$!). Wprowadzenie takiej surowej prędkości do członu różniczkującego `Kd` powoduje głośne brzęczenie i grzanie silników!
     - *Rozwiązanie produkcyjne:* Dyskretny filtr dolnoprzepustowy IIR 1. lub 2. rzędu (Butterworth z częstotliwością odcięcia ~80–150 Hz) albo obserwator stanu / pętla śledząca **PLL / Kalman Filter** estymująca gładką prędkość z kąta.
  2. `MuJoCo <motor>` wystawia żądany moment natychmiast, nawet przy maksymalnej prędkości obrotowej. Prawdziwy silnik BLDC przy wzroście prędkości generuje **siłę elektromotoryczną (Back-EMF)** $V_{\text{bemf}} = K_e \omega$, która odejmuje się od `24 V` szyny zasilającej — przy wysokich prędkościach maksymalny dostępny prąd (a więc i moment!) spada liniowo do zera!

---

### 7. Pułapka Mechaniczna: Tolerancje Wykonawcze, Pasowania Łożysk i Masa Złączna
- **Gdzie w kodzie:** [`products/pan_tilt_v01/mcad/pan_tilt/assembly.py`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/mcad/pan_tilt/assembly.py)
- **O czym musisz pamiętać przed wysłaniem plików `.step` na frezarkę CNC lub drukarkę 3D:**
  - W CAD otwór pod łożysko `Ø52 mm` ma nominalnie dokładnie `r = 26.000 mm`. Jeśli wydrukujesz `base_housing` z `PETG-GF` bez naddatku kompensującego skurcz otworu (`+0.15..0.25 mm`), łożysko nie wejdzie; jeśli wyfrezujesz `pan_yoke` na CNC bez specyfikacji tolerancji na rysunku wykonawczym 2D (np. pasowanie gniazda łożyska **`H7`**, kołki ustalające, prostopadłość osi `JNT_tilt_y` do `JNT_pan_z`), oba ramiona jarzma będą przekoszone i przekładnia będzie się zacinać w jednym punkcie obrotu!
  - Obecny budżet masy `0.735 kg` obejmuje główne bryły i ekwiwalent silników, ale w produkcyjnym BOM mechanicznym należy zawsze doliczyć **10–15% marży na elementy złączne** (śruby stalowe M3/M4, wkładki gwintowane *heat-set inserts*, łożyska kulkowe, paski zębate, złącza Molex i wiązki miedziane).

---

### 8. Heurystyka Deratingu w Stage 4 (`load_i >= 0.5`)
- **Gdzie w kodzie:** [`factory/ecad_checks/verify.py`](file:///Users/michalklos/Projects/ai/physical-factory/factory/ecad_checks/verify.py#L150-L153)
- **Szczegół w kodzie:**
  `is_series_bus_part = rail_id == "VBUS_24V" and load_i >= 0.5` — skrypt rozpoznaje elementy stojące szeregowo w głównej gałęzi zasilania (jak rezystor pomiarowy `R1` czy tranzystor ochrony przed odwrotną polaryzacją) po heurystyce `Load_I_A >= 0.5`. Gdyby elektronik wpisał na bezpieczniku lub dławiku wejściowym `Load_I_A = 0.2`, skrypt nie porównałby go z prądem szczytowym `sim_peak_bus_a` z symulacji MuJoCo!
- **Rozwiązanie produkcyjne:** Dodać jawny atrybut pola symbolu w KiCadzie: `Path_Role = series_main | branch_driver | shunt_clamp`, zamiast zgadywać rolę elementu po progu `0.5 A`.

---

### 9. Sztywny Schemat Chmury `cloud/app/main.py` vs. Wieloproduktowość Fazy 3
- **Gdzie w kodzie:** [`cloud/app/main.py`](file:///Users/michalklos/Projects/ai/physical-factory/cloud/app/main.py#L27-L56)
- **Szczegół architektoniczny:**
  Podczas gdy kompilator ICD, Stage 2–6 i `Viser` zostały w Fazie 3 uogólnione na dowolną topologię N-DOF (`pan_tilt_v01`, `cart_pole_v01` itd.), tabela SQLAlchemy `TelemetryRecord` w `cloud/app/main.py` nadal ma zaszyte na sztywno kolumny `pan_position_deg` i `tilt_position_deg` oraz importuje `cloud.generated.telemetry_pb2`.
- **Rozwiązanie produkcyjne:** Uogólnić schemat telemetrii chmurowej na powtarzalną listę stanów złączy `repeated JointTelemetry joints = 4;` (lub przechowywać zdekodowany wektor złączy w kolumnie JSONB / tabeli podrzędnej TimescaleDB indeksowanej po `(product_id, device_id, timestamp_us)`).

---

### 10. Bezpieczeństwo Funkcjonalne: E-Stop na GPIO MCU vs. Sprzętowy Tor STO (*Safe Torque Off*)
- **Gdzie w kodzie:** `spec/icd.yaml` (`ESTOP_SENSE_IN` na `GPIO 21`, akcja w opisie: `hardware_gate_cuts_drv8316_enable_immediately`) vs. `app_main.c` (odczyt `gpio_get_level(PIN_ESTOP_SENSE_IN)` w pętli głównej C).
- **Zasada inżynierii bezpieczeństwa (IEC 61508 / ISO 13849):**
  Jeśli przycisk grzybkowy **E-Stop** jest podłączony **wyłącznie** do pinu `GPIO` mikrokontrolera, to w razie zawieszenia się rdzenia MCU (np. martwa pętla, błąd wskaźnika, zatrzaśnięcie zegara) wciśnięcie E-Stopu **nie wyłączy silników**!
- **Rozwiązanie produkcyjne:** Prawdziwy tor **STO (*Safe Torque Off*)** musi działać **sprzętowo w logice dyskretnej poza MCU**: sygnał `ESTOP_N` oraz `SAFETY_ENABLE_OUT` z MCU przechodzą przez fizyczną bramkę logiczną **AND** (np. `SN74LVC1G08`), której wyjście steruje bezpośrednio pinami `nSLEEP` / `DRVOFF` układów `DRV8316` (lub odcina zasilanie bramek tranzystorów). Wtedy zarówno zawieszenie MCU (brak watchdoga), jak i fizyczne wciśnięcie grzybka odcina moment w mikrosekundach niezależnie od stanu oprogramowania!

---

## Część II: Twoja Checklista Audytowa przed Bramkami HITL

Zanim kiedykolwiek wpiszesz flagę `--approve-gate` lub `--human-approved`, przejdź przez poniższą krótką listę kontrolną Głównego Inżyniera:

| Bramka HITL (`factory-spec.yaml`) | O co musisz zapytać (i co otworzyć oczami!), zanim zatwierdzisz? |
| :--- | :--- |
| **1. `write_mutations_to_live_fusion_or_kicad_session`** | Czy mam czysty `git status` przed mutacją? Po mutacji: czy zmieniły się wyłącznie zamierzone elementy (`git diff`), a żadna istniejąca sieć lub zarys płytki `Edge.Cuts` nie przesunęły się przypadkowo? |
| **2. `commit_pcb_layout_for_high_current_or_rf_nets`** | 1) Jaka jest szerokość ścieżek / przekrój wylewek miedzi dla `VBUS_24V` i faz silnika (minimum kalkulator IPC-2152 dla $\Delta T \le 20^\circ\text{C}$)?<br>2) Czy kondensatory odsprzęgające ceramiczne `50 V` leżą `< 2 mm` od pinów `VM`/`PGND` każdego `DRV8316`?<br>3) Czy pad termiczny pod `DRV8316` ma siatkę przelotek do płaszczyzny `GND`?<br>4) Czy pod anteną `ESP32-S3` jest pusta strefa `keepout` na **wszystkich** warstwach miedzi? |
| **3. `waive_drc_erc_or_fea_warning`** | Dlaczego chcemy obniżyć próg lub zignorować ostrzeżenie, zamiast poprawić geometrię/schemat? Jeśli to FEA: czy sprawdziłem rozkład naprężeń w pliku `.frd` (czy maksimum to niegroźna osobliwość w ostrym narożniku utwierdzenia, czy realne przewężenie przekroju nośnego)? |
| **4. `trigger_physical_hil_actuator_motion_on_unverified_firmware`** | 1) Czy zasilacz laboratoryjny ma ustawione **sprzętowe ograniczenie prądowe (Current Limit CC)** na `1.0–1.5 A` podczas pierwszego uruchomienia (zamiast podłączać akumulator LiPo mogący oddać `100 A` i spalić ścieżki!)?<br>2) Czy mechanizm jest przykręcony do stołu, pole ruchu jest puste, a fizyczny wyłącznik zasilania mam pod ręką?<br>3) Czy najpierw sprawdziłem odczyt kątów z enkoderów „na sucho" (`CTRL_MODE_DISABLED`), obracając osie ręką i weryfikując znak przyrostu kąta? |
| **5. `release_manufacturing_package`** | 1) Czy otworzyłem wygenerowane pliki **Gerber i Excellon Drill** w niezależnej przeglądarce (`GerbView`) i sprawdziłem maskę lutowniczą, sitodruk, otwory przelotowe i orientację pinu #1 wszystkich układów scalonych?<br>2) Czy wszystkie części z `bom.csv` są faktycznie dostępne u dystrybutorów (Mouser / DigiKey / LCSC) w wybranych obudowach? |

---

## Część III: Droga od Obecnego Repo do Produktu Rynkowego (EVT → DVT → PVT)

W profesjonalnym przemyśle sprzętowym rozwój dzieli się na trzy twarde fazy walidacji. Oto gdzie znajduje się dziś Twoja fabryka i co dzieli ją od produktu komercyjnego:

1. **Proto / Architektura Cyfrowa (Stan obecny: `v0.1–v0.3`)**:
   - Masz działający kompilator kontraktów `spec/icd.yaml`, automatyczne generowanie CAD/MJCF/C11/Proto3, semantyczny weryfikator deratingu/pinów, zamkniętą pętlę SiL z wstrzykiwaniem błędów oraz interaktywny Digital Twin 3D. To fundament, którego brakuje 95% startupów sprzętowych!
2. **EVT (*Engineering Validation Test* — Pierwszy działający sprzęt na stole)**:
   - Uzupełnienie schematu KiCad o pełne obwody aplikacyjne not katalogowych i prawdziwe footprinty, wytrasowanie 4-warstwowej płytki PCB przez człowieka.
   - Dokończenie warstwy sprzętowej `ESP32-S3` (`MCPWM` 3-phase FOC, `SPI` DMA `AS5048A`, filtr prędkości, protokół 8-bajtowych ramek `CAN 2.0B` + `Protobuf` po USB/Wi-Fi, sprzętowa bramka AND dla toru E-Stop STO).
   - Wykonanie pierwszych części mechanicznych z tolerancjami pod łożyska, uruchomienie na zasilaczu z limitem prądowym i zamknięcie pętli `factory sim calibrate`.
3. **DVT (*Design Validation Test* — Zamrożenie konstrukcji i testy środowiskowe/EMC)**:
   - Analiza MES 2. rzędu (`C3D10`) z analizą zmęczeniową i modalną (częstotliwości rezonansowe konstrukcji powyżej pasma regulatora!).
   - Testy długotrwałe (*burn-in* — 72 godziny ciągłej pracy `Figure-8` w temperaturze otoczenia $40^\circ\text{C}$ z kamerą termowizyjną mierzącą temperaturę `DRV8316` i uzwojeń silników).
   - Pre-compliance **EMC/EMI** (emisja promieniowana z kabli silnikowych PWM 25 kHz, odporność na wyładowania elektrostatyczne ESD $\pm 4/8\text{ kV}$ na złączach).
4. **PVT (*Production Validation Test* — Powtarzalność seryjna i kalibracja fabryczna)**:
   - Stworzenie automatycznego przyrządu testowego na koniec linii montażowej (**EOL Test Jig**), w którym `factory eval hil` automatycznie wgrywa firmware, kalibruje offset zera enkoderów magnetycznych, mierzy prąd biegu jałowego (wykrywając źle wciśnięte łożysko w 10 sekund!) i zapisuje certyfikat narodzin egzemplarza (numer seryjny + parametry kalibracji) w bazie danych.
