# Akademia Physical Factory — Plan Nauki End-to-End

Ten katalog zawiera kompletny, praktyczny podręcznik inżynierski do projektu **Invisible Factory / Cyber-Physical Product Factory** ([factory-spec.yaml](file:///Users/michalklos/Projects/ai/physical-factory/context/foundation/factory-spec.yaml)). Materiały zostały zaprojektowane dla osoby, która **umie już programować** oraz **zna podstawy elektroniki, robotyki i automatyki**, a jej celem jest **pełne, produkcyjne zrozumienie systemu od podszewki** — tak aby pełnić rolę Głównego Inżyniera (Principal Hardware/Systems Architect), a nie bezkrytycznie zatwierdzać wynik pracy agentów AI (*vibecoding*).

---

## 1. Mapa Systemu: Co tak naprawdę buduje ta fabryka?

Projekt realizuje paradygmat **Spec-Driven Hardware & Software Co-Design**: z jednego, silnie typowanego dokumentu interfejsów (`spec/icd.yaml`) generowane i weryfikowane są artefakty mechaniczne, elektroniczne, symulacyjne, wbudowane (firmware) i chmurowe (Digital Twin).

```mermaid
flowchart TD
    FS["factory-spec.yaml (Inwarianty Fabryki i Governance HITL)"] --> ICD["products/<id>/spec/icd.yaml (SSOT Produktu)"]
    REQ["spec/requirements.yaml (KPI i Scenariusze Eval)"] --> S1
    PROTO["spec/contracts/telemetry.proto (Kontrakt Wire)"] --> S1
    ICD --> S1["Stage 1: Spec & Contract Compile (Pydantic v2 + Jinja2 + protoc)"]

    S1 -->|"icd_params.json"| S2["Stage 2: MCAD Sync & Geometry (build123d -> STEP, COL_*.stl, mass_properties.json)"]
    S1 -->|"icd_pins.h, icd_limits.h, telemetry_wire.c"| S5["Stage 5: Software Factory (C11 Firmware + HAL Isolation + FastAPI Cloud)"]
    S1 -->|"Piny, szyny zasilania, derating"| S4["Stage 4: ECAD & Harnesses (KiCad 9.x ERC/DRC + WireViz + Semantic Diff)"]

    S2 -->|"Tensory bezwładności + siatki STL + ramki JNT_*"| S3["Stage 3: Kinematics, Dynamics & FEA (MuJoCo mj_inverse + Gmsh/CalculiX ccx)"]
    S4 -->|"pcb.step (sprawdzenie kolizji 3D z obudową)"| S2
    S3 -->|"actuator_sizing.json (prąd szczytowy szyny 24V)"| S4

    S3 -->|"robot.mjcf"| S6["Stage 6: Closed-Loop SiL & HIL Evals (MuJoCo + ctypes C11 + Fault Injection)"]
    S5 -->|"lib<product>_core.so/.dylib"| S6
    S6 --> TWIN["Live Digital Twin (Viser 3D + Lichtblick .mcap + Kalibracja Sim-to-Real)"]
```

W repozytorium znajdują się obecnie **dwa kompletne produkty referencyjne**, na których będziesz ćwiczyć:
1. **[`pan_tilt_v01`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/spec/icd.yaml)** — 2-osiowy, w pełni aktowany gimbal obrotowy (2× złącze `revolute`, 2× BLDC z przekładnią 5:1, regulator **PID + kompensacja grawitacji**).
2. **[`cart_pole_v01`](file:///Users/michalklos/Projects/ai/physical-factory/products/cart_pole_v01/spec/icd.yaml)** — samobalansujące wahadło odwrócone na wózku liniowym (złącze `prismatic` napędzane + pasywne złącze `revolute` `actuated: false` — układ niedoaktowany stabilizowany regulatorem stanu **LQR**).

---

## 2. Zmiana Mentalności: Gdzie intuicja czysto programistyczna zawodzi?

Jako programista masz ogromną przewagę przy zrozumieniu kompilatora ICD, Pydantic, CI/CD w Dockerze, FastMCP czy serializacji Protobuf. Aby jednak nie wpaść w pułapkę *vibecodingu*, musisz przestawić myślenie w 5 obszarach:

| Obszar | Intuicja z czystego Software'u | Rzeczywistość Cyber-Fizyczna (Hardware / Mechatronika) |
| :--- | :--- | :--- |
| **Zielone testy w CI** | „Testy przeszły = kod działa na produkcji" | Zielone CI dowodzi tylko spójności **modelu matematycznego**, który sam zdefiniowałeś. Jeśli model pomija indukcyjność uzwojeń, luz przekładni albo koncentrację naprężeń przy śrubie M3, fizyczny sprzęt ulegnie awarii mimo `PASS` w Stage 1–6. |
| **Jednostki i układy osi** | Liczba to `float` | `float` bez jednostki i układu odniesienia zabija sprzęt. `build123d` liczy w `mm`, Fusion API w `cm`, KiCad wewnątrz w `nm`, `MuJoCo` i `LQR` w `m` i `rad`, a `CalculiX` nie ma żadnych wbudowanych jednostek (wymaga spójnego układu `mm-N-MPa-t`). Odwrócenie znaku osi `+Y` zmienia ujemne sprzężenie zwrotne w dodatnie (natychmiastowy rozbieg silnika do odbojnika). |
| **Zasilanie i ciepło** | Funkcja działa tak samo w 1. ms i po 10 minutach | Ograniczeniem silnika i elektroniki prawie nigdy nie jest moc chwilowa, lecz **całka ciepła** ($I_{\text{RMS}}^2 R$) oraz **energia stanów przejściowych** (np. hamujący silnik BLDC pompuje napięcie szyny `24 V` powyżej `40 V` i przebija tranzystory MOSFET). |
| **Czas i współbieżność** | `await asyncio.sleep(0.001)` (~1–15 ms, nic się nie stanie) | W pętli sterowania 1 kHz lub komutacji FOC 25 kHz jitter rzędu 500 µs oznacza utratę marginesu fazy, słyszalny pisk uzwojeń i oscylacje. W kodzie czasu rzeczywistego (`ISR` / pętla sterowania) obowiązuje **zero `malloc`**, deterministyczny czas wykonania (WCET) i sprzętowe watchodogi. |
| **Komunikacja po kablach** | `POST /api` wyśle dowolny JSON/Protobuf (kilka KB) | Klasyczna ramka `CAN 2.0B` niesie **maksymalnie 8 bajtów** ładunku, linia `SPI` prowadzona przez ruchomy przegub obok kabli fazowych PWM 25 kHz zbiera zakłócenia elektromagnetyczne (wymaga sum kontrolnych/parzystości), a utrata komunikacji wymaga zdefiniowanego stanu bezpiecznego (*fail-safe*). |

---

## 3. Spis Modułów Podręcznika

Czytaj moduły po kolei — każdy rozdział łączy **teorię inżynierską**, **analizę konkretnych plików w tym repozytorium** oraz **wskazówki audytowe**:

1. **[Moduł 1: Architektura Fabryki, Kontrakt ICD (SSOT) i Governance (HITL & MCP)](./01_architektura_fabryki_icd_i_governance.md)**
   - Inwarianty `factory-spec.yaml`, separacja *Authoring Plane* vs *Verification Plane*, walidacja krzyżowa w Pydantic v2, generowanie kodu C/Python/JSON, łańcuchy SHA-256 i Git-LFS, Scoped MCP (`<= 40` narzędzi, read-only), silnik iteracji `factory iterate`.
2. **[Moduł 2: Code-CAD (`build123d`), Kinematyka, Dynamika Odwrotna i MES/FEA (`CalculiX`)](./02_mcad_kinematyka_dynamika_i_fea.md)**
   - Geometria B-Rep vs Mesh, parametryczne modelowanie w `build123d`, twierdzenie Steinera i pełne tensory bezwładności, kompilacja `CAD -> MJCF`, dynamika odwrotna `mj_inverse`, dobór silników (Peak vs RMS) oraz pełna analiza pliku MES [pan_yoke_stall.inp](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/artifacts/fea/pan_yoke_stall.inp).
3. **[Moduł 3: Elektronika Produkcyjna (ECAD), Zasilanie Napędów, Derating, Wiązki i EMC/RF](./03_ecad_zasilanie_wiazki_i_emc.md)**
   - Drzewo zasilania `24V -> 5V -> 3.3V`, energia regeneracji i dobór TVS (`SMBJ24A`), matematyka deratingu komponentów, anatomia `KiCad 9.x`, dlaczego `0 ERC/DRC` to za mało (`R-03`), wiązki `WireViz` (AWG, hollow shaft) oraz twarde reguły projektowania PCB dla mostków `DRV8316` i anteny 2.4 GHz `ESP32-S3`.
4. **[Moduł 4: Embedded Firmware, Teoria Sterowania (PID vs LQR), FOC i Protokoły Binarne](./04_firmware_sterowanie_i_komunikacja.md)**
   - Izolacja HAL, PID z kompensacją grawitacji i conditional anti-windup (`pan_tilt_v01`), regulator stanu LQR dla wahadła odwróconego (`cart_pole_v01`), zasada działania 3-fazowego FOC, maszyna stanów Safety Interlocks, magistrale `CAN 2.0B / SPI / I2C` oraz ręcznie kodowany binarny `Protobuf (proto3)` bez alokacji sterty (`telemetry_wire.c`).
5. **[Moduł 5: Digital Twin (`MuJoCo`, `Viser`, `MCAP`), Pętle SiL/HIL i Kalibracja Sim-to-Real](./05_digital_twin_sil_hil_i_kalibracja.md)**
   - Fizyka i kontakty w `MuJoCo`, mostek `ctypes` (`fast_loop` vs `qemu-system-xtensa`/`Renode`), kwaterniony i drzewo sceny 3D w `Viser`, logowanie `.mcap` dla `Lichtblick`/`Foxglove`, dwukierunkowy kanał `FastAPI WebSocket`, testy `Fault Injection` oraz estymacja tarcia Coulomba i tłumienia metodą najmniejszych kwadratów.
6. **[Moduł 6: Podręcznik Głównego Inżyniera — Anty-Vibecoding, Audyt Kodu i Droga do Produkcji](./06_anty_vibecoding_audyt_i_droga_do_produkcji.md)**
   - **Lektura obowiązkowa:** 10 konkretnych luk i uproszczeń znalezionych bezpośrednio w obecnym kodzie projektu (od limitu 8 bajtów CAN w `hal_drivers.c`, przez elementy `C3D4` w `CalculiX`, po piny `passive` w `sch_builder.py`), checklista audytowa dla każdej bramki HITL oraz mapa drogowa **EVT → DVT → PVT**.

---

## 4. Plan Nauki Krok po Kroku (6 Tygodni / 6 Sprintów Praktycznych)

Nie ucz się wyłącznie przez czytanie — po każdym module wykonaj przypisane **Laboratorium Praktyczne** w terminalu na tym repozytorium.

### Tydzień 1: Kontrakty Systemowe, SSOT i Pipeline Deterministyczny
- **Lektura:** [Moduł 1](./01_architektura_fabryki_icd_i_governance.md) + [factory-spec.yaml](file:///Users/michalklos/Projects/ai/physical-factory/context/foundation/factory-spec.yaml) + [factory/icd/validator.py](file:///Users/michalklos/Projects/ai/physical-factory/factory/icd/validator.py).
- **Lab 1 (Zepsuj i napraw kontrakt):**
  1. Uruchom `uv run factory products` oraz `uv run factory info -p pan_tilt_v01`.
  2. W pliku `products/pan_tilt_v01/spec/icd.yaml` celowo zmień `gpio: 4` na `gpio: 0` (zarezerwowany pin strappingowy `ESP32-S3`) albo zmniejsz `rated_abs_max_v` sterownika `DRV8316` z `40.0` na `38.0`.
  3. Uruchom `uv run factory validate -p pan_tilt_v01` i prześledź, który walidator złapał błąd. Cofnij zmianę (`git checkout -- products/pan_tilt_v01/spec/icd.yaml`).
  4. Przetestuj analizę wpływu zmian: zmień lokalnie masę ładunku `nominal_mass_kg` i uruchom `uv run factory diff -p pan_tilt_v01` (sprawdź, które etapy `1..6` i bramki HITL zostały oznaczone).

### Tydzień 2: Geometria B-Rep, Bezwładność, Dynamika i MES (FEA)
- **Lektura:** [Moduł 2](./02_mcad_kinematyka_dynamika_i_fea.md) + [assembly.py](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/mcad/pan_tilt/assembly.py) + [mjcf_compiler.py](file:///Users/michalklos/Projects/ai/physical-factory/factory/sim/mjcf_compiler.py) + [dynamics_and_fea.py](file:///Users/michalklos/Projects/ai/physical-factory/factory/sim/dynamics_and_fea.py).
- **Lab 2 (Ręczna weryfikacja fizyki i FEA):**
  1. Otwórz [mass_properties.json](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/artifacts/mcad/mass_properties.json) i ręcznie przelicz na kartce moment grawitacyjny osi Tilt dla ładunku `0.50 kg` na ramieniu `45 mm` ($\tau_g = m g L \approx 0.5 \cdot 9.81 \cdot 0.045 \approx 0.221\text{ Nm}$). Porównaj ten wynik ze stałą `-0.24f` w [pan_tilt_controller.c](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/firmware/src/pan_tilt_controller.c#L198) (uwzględniającą masę samego uchwytu `tilt_bracket` i płytki `payload_plate`!).
  2. Otwórz [actuator_sizing.json](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/artifacts/sim/actuator_sizing.json) oraz [fea_summary.json](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/artifacts/fea/fea_summary.json).
  3. Zbuduj kontener weryfikacyjny (`docker compose -f infra/docker/docker-compose.verify.yml run --rm verify uv run factory verify -p pan_tilt_v01 --stage 3`) i zmodyfikuj gęstość siatki `mesh_min`/`mesh_max` w `dynamics_and_fea.py`, obserwując jak zmienia się maksymalne naprężenie von Misesa (zjawisko zbieżności siatki — *mesh convergence*).

### Tydzień 3: Elektronika, Zasilanie, Wiązki i Walidacja Semantyczna ECAD
- **Lektura:** [Moduł 3](./03_ecad_zasilanie_wiazki_i_emc.md) + [ecad_checks/verify.py](file:///Users/michalklos/Projects/ai/physical-factory/factory/ecad_checks/verify.py) + [pan_tilt_harness.yml](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/ecad/harnesses/pan_tilt_harness.yml) + [test_stage4_ecad.py](file:///Users/michalklos/Projects/ai/physical-factory/tests/test_stage4_ecad.py).
- **Lab 3 (Audyt schematu i wiązek):**
  1. Otwórz plik `products/pan_tilt_v01/ecad/kicad/pan_tilt_controller.kicad_sch` oraz `pan_tilt_controller.kicad_pcb` w aplikacji desktopowej **KiCad 9.x**.
  2. Przeczytaj testy negatywne w `tests/test_stage4_ecad.py` (`uv run pytest tests/test_stage4_ecad.py`), które udowadniają ryzyko `R-03` (zamiana pinów i zaniżone napięcie kondensatora na szynie `24 V`).
  3. Pobierz oficjalną notę katalogową Texas Instruments **DRV8316** oraz **LMR33630** i wypisz wszystkie zewnętrzne elementy pasywne z sekcji *Typical Application*, których brakuje jeszcze w automatycznie generowanym szkielecie `sch_builder.py`.

### Tydzień 4: Firmware C11, Regulatory PID/LQR i Protokoły Binarne
- **Lektura:** [Moduł 4](./04_firmware_sterowanie_i_komunikacja.md) + [pan_tilt_controller.c](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/firmware/src/pan_tilt_controller.c) + [cart_pole_controller.c](file:///Users/michalklos/Projects/ai/physical-factory/products/cart_pole_v01/firmware/src/cart_pole_controller.c) + [telemetry_wire.c](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/firmware/generated/telemetry_wire.c).
- **Lab 4 (Strojenie regulatorów i dekodowanie bajtów Proto3):**
  1. W `pan_tilt_controller.c` zakomentuj na chwilę warunek `if (fabsf(pan_err_deg) < 6.0f)` (wyłączając *conditional anti-windup*) albo wyzeruj człon różniczkujący `- 0.20f * pan_vel_rad`. Uruchom `uv run factory eval sil -p pan_tilt_v01` i obejrzyj wygenerowany wykres `products/pan_tilt_v01/artifacts/sim/sil_step_response.svg` — zobacz na własne oczy oscylacje i przeregulowanie!
  2. Zdekoduj ręcznie (bajt po bajcie w Pythonie lub na kartce) tablicę bajtów zwróconą przez `sil_encode_telemetry` w [factory/software_checks/verify.py](file:///Users/michalklos/Projects/ai/physical-factory/factory/software_checks/verify.py#L228-L250), odnajdując tagi `Varint` i 4-bajtowe liczby `float` IEEE-754.

### Tydzień 5: Digital Twin 3D, SiL Fault Injection i Kalibracja Sim-to-Real
- **Lektura:** [Moduł 5](./05_digital_twin_sil_hil_i_kalibracja.md) + [viser_twin.py](file:///Users/michalklos/Projects/ai/physical-factory/cloud/twin/viser_twin.py) + [sil_runner.py](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/evals/sil/sil_runner.py) + [calibrate.py](file:///Users/michalklos/Projects/ai/physical-factory/factory/sim/calibrate.py).
- **Lab 5 (Interaktywny Digital Twin i wstrzykiwanie awarii):**
  1. Zainstaluj zależności symulacji/bliźniaka (`uv sync --extra sim --extra twin`) i uruchom żywy Digital Twin:
     - `uv run factory twin run -p pan_tilt_v01 --record-mcap /tmp/pan_tilt.mcap`
     - `uv run factory twin run -p cart_pole_v01`
  2. Otwórz `http://127.0.0.1:8080`, pobaw się suwakami, uderz wahadło przyciskiem `Apply Pendulum Push (+0.8 rad/s)` i przetestuj każdy przełącznik w zakładce `Safety & Fault Injection`.
  3. Otwórz nagrany plik `.mcap` w darmowej aplikacji **Lichtblick** (lub Foxglove) i wykreśl przebiegi pozycji, momentów oraz aktywnych kodów błędów w czasie.

### Tydzień 6: Audyt Produkcyjny i Własny Produkt od Zera
- **Lektura:** [Moduł 6](./06_anty_vibecoding_audyt_i_droga_do_produkcji.md).
- **Lab 6 (Egzamin Głównego Inżyniera):**
  1. Wygeneruj nowy szkielet produktu komendą `uv run factory init scara_arm_v01 --topology revolute_2dof` (w gałęzi eksperymentalnej).
  2. Przeprowadź pełny audyt `pan_tilt_v01` według listy 10 punktów z Modułu 6 i zaplanuj poprawkę jednego z realnych wąskich gardeł produkcyjnych (np. przejście w FEA z elementów `C3D4` na kwadratowe `C3D10` albo zaprojektowanie protokołu ramek 8-bajtowych CAN PDO obok strumienia Protobuf po USB/Wi-Fi).

---

## 5. Kryterium Mistrzostwa: Kiedy przestajesz „vibecodować"?

Możesz uznać, że rozumiesz tę fabrykę na poziomie produkcyjnym, gdy potrafisz bez zaglądania w podpowiedzi AI odpowiedzieć na 7 pytań:
1. Dlaczego zmiana masy ładunku o `+0.2 kg` w `spec/icd.yaml` może wymusić wymianę bezpiecznika, ścieżek miedzi lub kondensatorów na PCB w Stage 4?
2. Skąd biorą się wyrazy pozadiagonalne ($I_{xy}, I_{xz}, I_{yz}$) w tensorze bezwładności i jak błąd w twierdzeniu Steinera przekłamuje odpowiedź skokową w MuJoCo?
3. Dlaczego plik `pan_yoke_stall.inp` z elementami `C3D4` zawyża sztywność konstrukcji i współczynnik bezpieczeństwa `SF`?
4. Co dokładnie dzieje się z energią kinetyczną gimbala podczas gwałtownego hamowania i który element na schemacie chroni `DRV8316` przed przebiciem powyżej `40 V`?
5. Dlaczego ramka `TelemetryFrame` zakodowana w `Proto3` nie zmieści się w pojedynczej ramce klasycznego `CAN 2.0B` na kontrolerze `ESP32-S3 TWAI`?
6. Dlaczego regulator LQR w `cart_pole_v01` musi najpierw pchnąć wózek w stronę *przeciwną* do docelowego przesunięcia, aby stabilnie przemieścić wahadło odwrócone (układ nieminimalnofazowy)?
7. Których 5 operacji agent AI w tej fabryce **nigdy** nie ma prawa wykonać bez Twojego świadomego podpisu HITL i co dokładnie sprawdzasz przed wpisaniem `--human-approved`?
