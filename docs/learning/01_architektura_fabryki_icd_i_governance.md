# Moduł 1: Architektura Fabryki, Kontrakt ICD (SSOT) i Governance (HITL & MCP)

## 1. Dlaczego tradycyjny proces projektowania sprzętu się rozjeżdża?

W klasycznej firmie budującej roboty lub urządzenia IoT każdy zespół ma własne „źródło prawdy":
- Mechanik trzyma wymiary i otwory montażowe w plikach CAD (`SolidWorks` / `Fusion`).
- Elektronik trzyma przypisanie pinów MCU i napięcia zasilania w arkuszu Excela oraz schemacie `KiCad`/`Altium`.
- Programista embedded wpisuje numery `GPIO`, limity kątów i kody błędów ręcznie w `#define` w C/C++.
- Zespół chmurowy i symulacyjny utrzymuje osobne pliki `URDF`/`MJCF` i schematy JSON/Protobuf.

**Skutek:** Mechanik przesuwa środek masy o `12 mm`, elektronik zamienia dwa piny PWM, żeby łatwiej poprowadzić ścieżki na PCB, a firmware dowiaduje się o obu zmianach dopiero wtedy, gdy po 6 tygodniach czekania na produkcję płytka staje w płomieniach na stole laboratoryjnym.

**Physical Factory** rozwiązuje ten problem architekturą kompilatora międzydomenowego:
1. **[`context/foundation/factory-spec.yaml`](file:///Users/michalklos/Projects/ai/physical-factory/context/foundation/factory-spec.yaml)** definiuje **niezmienniki samej fabryki** (jakie jednostki są dozwolone, jak działają etapy 1–6, jakie uprawnienia mają agenci AI).
2. **`context/phase<N>/`** przechowuje zamrożone decyzje architektoniczne (`D-01..D-06`, `INF-01..INF-08`, `P2-D01..D05`, `P3-D01..D03`) oraz rejestr ryzyk (`R-01..R-10`).
3. **`products/<id>/spec/icd.yaml`** (*Interface Control Document*) jest **Jedynym Źródłem Prawdy (SSOT)** dla konkretnego produktu — żaden wymiar sprzęgający domeny, żaden pin GPIO, żadna szyna zasilania i żaden kod błędu nie może zostać „wymyślony" lokalnie w C czy w CAD poza tym plikiem.

---

## 2. Dwie Płaszczyzny Wykonania: Authoring Plane vs. Verification Plane (`R-01`)

Jednym z najważniejszych konceptów architektonicznych w [`factory-spec.yaml`](file:///Users/michalklos/Projects/ai/physical-factory/context/foundation/factory-spec.yaml#L35-L45) jest twardy podział na dwie płaszczyzny:

```mermaid
flowchart LR
    subgraph AP["Authoring Plane (Stacja Robocza macOS/Windows)"]
        H["Inżynier + Agent AI"]
        MCP1["build123d_mcp.py (6 narzędzi, stdio)"]
        MCP2["kicad_mcp.py (7 narzędzi, kipy IPC, READ-ONLY)"]
        GUI["KiCad 9.x GUI / CAD Viewport"]
        H --> MCP1
        H --> MCP2
        MCP2 -.->|"Lokalne gniazdo IPC"| GUI
    end

    subgraph GIT["Git + Git-LFS (Neutralne Artefakty)"]
        TEXT["icd.yaml, *.py, *.c, *.kicad_sch, *.kicad_pcb, netlist.xml, bom.csv, robot.mjcf"]
        BIN["*.step, *.stl, COL_*.stl, *.glb (Git-LFS)"]
    end

    subgraph VP["Verification Plane (Headless Linux Docker linux/amd64)"]
        S16["factory verify (Stages 1..6: Pydantic, build123d, MuJoCo/OSMesa, Gmsh/CalculiX, kicad-cli, gcc/cppcheck, pytest)"]
    end

    AP -->|"Commit na feature branch"| GIT
    GIT -->|"Tylko pliki z repo, zero GUI!"| VP
```

### Dlaczego ten podział jest krytyczny?
Narzędzia desktopowe (np. Autodesk Fusion albo żywe API IPC otwartego okna KiCada) wymagają serwera graficznego, zalogowanego konta użytkownika, działają jednowątkowo na głównym wątku UI i potrafią zawiesić się przy wsadowych operacjach RPC (`R-01`, `R-05`). Gdyby Twoje CI zależało od uruchomionego okna programu CAD, **nigdy nie uzyskałbyś deterministycznej bramki merge'owania na GitHub Actions**.

Dlatego:
- **Authoring Plane** służy do tworzenia i inspekcji projektu na gałęzi roboczej.
- **Verification Plane** ([`infra/docker/Dockerfile.verify`](file:///Users/michalklos/Projects/ai/physical-factory/infra/docker/Dockerfile.verify)) to bezgłowy (*headless*) kontener Ubuntu 24.04 `linux/amd64` (na Apple Silicon uruchamiany przez Rosetta 2 dla 100% bitowej zgodności z serwerami CI — `INF-R01`), który konsumuje wyłącznie zacommitowane pliki i neutralne formaty wymiany (`STEP`, `STL`, `mass_properties.json`, `netlist.xml`, `bom.csv`, `MJCF`), renderując grafikę 3D programowo przez bufor `OSMesa` (`MUJOCO_GL=osmesa`).

---

## 3. Kanoniczne Jednostki SI i Granice Konwersji (`R-05`)

Katastrofa sondy *Mars Climate Orbiter* (utrata sondy przez pomylenie funtów-siły `lbf·s` z niutonosekundami `N·s`) powtarza się w projektach mechatronicznych codziennie, bo każdy pakiet inżynierski używa innych jednostek wewnętrznych:

| Narzędzie / Warstwa | Jednostki wewnętrzne narzędzia | Jak fabryka wymusza spójność? |
| :--- | :--- | :--- |
| **`spec/icd.yaml` (SSOT)** | **`mm`, `kg`, `deg`, `Nm`, `N`, `V`, `A`, `Hz`** | Wymuszone typami `Literal[...]` w [`CanonicalUnits`](file:///Users/michalklos/Projects/ai/physical-factory/factory/icd/models.py#L19-L28). |
| **`build123d` (OpenCASCADE)** | `mm` (objętość w `mm³`, moment geometryczny $\int r^2 dV$ w `mm⁵`) | W [`assembly.py`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/mcad/pan_tilt/assembly.py#L28-L31): masa $m = V_{\text{mm}^3} \cdot 10^{-9} \cdot \rho$, bezwładność $I = I_{\text{geom,mm}^5} \cdot \rho \cdot 10^{-15}\ [\text{kg}\cdot\text{m}^2]$. |
| **`KiCad 9.x` IPC (`kipy`)** | Nanometry (`nm`, $1\text{ mm} = 10^6\text{ nm}$) | W [`kicad_mcp.py`](file:///Users/michalklos/Projects/ai/physical-factory/infra/mcp/kicad_mcp.py#L24) natychmiastowe mnożenie pozycji przez `NM_TO_MM = 1e-6` na granicy adaptera. |
| **`MuJoCo` (`robot.mjcf`)** | Metry (`m`), kilogramy (`kg`), `kg·m²` (kąty w MJCF ustawione na `angle="degree"`, ale w API C/Python `data.qpos` dla złączy obrotowych to **radiany**!) | W [`mjcf_compiler.py`](file:///Users/michalklos/Projects/ai/physical-factory/factory/sim/mjcf_compiler.py#L337-L355) siatki STL pozostają w `mm`, ale dostają atrybut `scale="0.001 0.001 0.001"`, a pozycje `pos` są mnożone przez `MM_TO_M = 1e-3`. |
| **`CalculiX` (`*.inp`)** | **Brak jednostek!** Solver liczy czyste macierze liczbowe | Używamy spójnego układu **mm – N – MPa – tona ($10^3\text{ kg}$)**: długość w `mm`, siła w `N` $\implies$ ciśnienie/moduł Younga w $\text{N}/\text{mm}^2 = \text{MPa}$ ($E_{\text{Al6061}} = 68900\text{ MPa}$). |
| **Regulatory C11 (`PID` / `LQR`)** | Interfejs zewnętrzny w `mm`/`deg`, prawa fizyki wewnątrz w `m`/`rad` | Jawne konwersje `DEG_TO_RAD` i `MM_TO_M_F` na wejściu funkcji `*_step()`. |

> [!IMPORTANT]
> **Złota zasada audytu jednostek:** Ilekroć widzisz w kodzie wzmocnienie regulatora (np. `Kp = 4.20f`), natychmiast zapytaj: *`4.20` czego na co?* W [`pan_tilt_controller.c`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/firmware/src/pan_tilt_controller.c#L200) błąd jest przeliczony na radiany, więc `4.20` ma wymiar $\text{Nm}/\text{rad}$ ($\approx 0.073\text{ Nm}/\text{deg}$). Gdyby ktoś podał błąd w stopniach bez `DEG_TO_RAD`, wzmocnienie wzrosłoby **57,3 razy** i układ natychmiast wpadłby w nasycenie!

---

## 4. Stage 1 od podszewki: Walidacja Semantyczna i Kompilator ICD

Przeanalizuj trzy pliki tworzące serce Stage 1 (`factory/icd/`):
1. **[`models.py`](file:///Users/michalklos/Projects/ai/physical-factory/factory/icd/models.py)** — modele `Pydantic v2` z `ConfigDict(extra="forbid")`. Oznacza to, że literówka w nazwie pola YAML (np. `max_curren_a` zamiast `max_current_a`) nie zostanie po cichu zignorowana, tylko natychmiast zatrzyma kompilację. Zwróć uwagę na walidatory `@model_validator(mode="after")`:
   - `PowerRail._check_voltage_ordering`: wymusza fizyczną nierówność $V_{\min} < V_{\text{nom}} < V_{\max} \le V_{\text{clamp}}$.
   - `JointMotionLimit._check_bounds`: sprawdza, czy po odjęciu marginesów programowych (`2 * soft_margin`) zostaje w ogóle dodatni zakres ruchu!
   - `ICDDocument._check_cross_section_integrity`: weryfikuje klucze obce między sekcjami (czy każda magistrala i każdy driver wskazują na istniejącą szynę `power_rails` oraz istniejące złącze `joints`).
2. **[`validator.py`](file:///Users/michalklos/Projects/ai/physical-factory/factory/icd/validator.py)** — walidacja reguł domenowych, których sam JSON Schema nie wyrazi:
   - **Kolizje sprzętowe MCU (`check_pin_and_bus_conflicts`)**: sprawdza duplikaty numerów `GPIO`, duplikaty nazw sieci `net_name`, użycie zarezerwowanych pinów systemowych (`reserved_system_pins: [0, 3, 26..32, 45, 46]` w `ESP32-S3`, które służą do boot-strappingu oraz wewnętrznej pamięci SPI Flash/PSRAM!), kolizje adresów `I2C`/`CAN` na jednej magistrali oraz brakujące lub współdzielone linie `Chip Select` na `SPI`.
   - **Wczesny Derating Sterowników**: już na etapie pisania YAML sprawdza, czy napięcie szyny po zadziałaniu zabezpieczenia TVS (`transient_clamp_max_v = 28.0 V`) nie przekracza dopuszczalnego napięcia maksymalnego układu scalonego po uwzględnieniu marży bezpieczeństwa ($40.0\text{ V} \cdot (1 - 0.30) = 28.0\text{ V}$).
   - **Zgodność międzyplikowa (`validate_cross_artifact_contracts`)**: parsuje `enum FaultCode` bezpośrednio z pliku `telemetry.proto` i porównuje go 1:1 z listą `fault_codes` w `icd.yaml` oraz z oczekiwanymi błędami w `spec/requirements.yaml`.
3. **[`compiler.py`](file:///Users/michalklos/Projects/ai/physical-factory/factory/icd/compiler.py)** — generator kodu oparty o szablony `Jinja2` (`StrictUndefined`) i `protoc`:
   - Generuje `spec/schemas/icd.schema.json` (podpowiedzi i walidacja w IDE podczas edycji YAML).
   - Generuje nagłówki C `firmware/generated/icd_pins.h` oraz `icd_limits.h`.
   - Generuje bezstertowy kodek binarny C `firmware/generated/telemetry_wire.h/.c`.
   - Generuje tabelę parametrów geometrycznych `artifacts/params/icd_params.json`.
   - Kompiluje `spec/contracts/telemetry.proto` do `artifacts/cloud/telemetry_pb2.py`.

### Po co istnieje flaga `factory compile --check-diff`?
W CI (Stage 1) kompilator nie nadpisuje plików po cichu — renderuje je w pamięci / katalogu tymczasowym i porównuje bajt po bajcie z tym, co programista zacommitował do Gita. Jeśli ktoś wyedytował ręcznie `icd_pins.h` z pominięciem `spec/icd.yaml` (albo zmienił `icd.yaml` i zapomniał przebudować artefaktów), Stage 1 blokuje merge z błędem `drifted_files`.

---

## 5. Proweniencja Kryptograficzna (SHA-256) i Git-LFS (`SC-01`, `R-06`)

Pliki binarne CAD (`*.step`, `*.stl`, `*.glb`) są duże i nie dają się czytelnie porównywać przez `git diff`. Dlatego:
1. Duże binaria geometrii trafiają do **Git-LFS** (zgodnie z polityką w `factory-spec.yaml`), natomiast wszystkie metadane inżynierskie (`mass_properties.json`, `actuator_sizing.json`, `fea_summary.json`, `netlist.xml`, `bom.csv`, `robot.mjcf`) są czystym tekstem w standardowym Gicie.
2. Każdy wygenerowany artefakt pośredni zawiera **stempel kryptograficzny SHA-256** swojego źródła:
   - `mass_properties.json` zapisuje zarówno `source_icd_sha256` (skrót pliku `spec/icd.yaml`), jak i `mcad_source_sha256` (skrót wszystkich plików `mcad/**/*.py` obliczony w [`compute_mcad_tree_sha256`](file:///Users/michalklos/Projects/ai/physical-factory/factory/mcad_checks/verify.py#L48-L53)).
   - Stage 2, Stage 3 i Stage 6 porównują te skróty z bieżącym `spec/icd.yaml`. Dzięki temu **niemożliwe jest przepchnięcie przez CI przestarzałych wyników symulacji FEA lub starego modelu STEP po zmianie specyfikacji**.

---

## 6. Scoped MCP, Silnik Iteracji i Bramki HITL

### Dlaczego serwery MCP w `infra/mcp/` mają limit `<= 40` narzędzi i tryb `read-only`? (`R-04`)
Gotowe, społecznościowe serwery MCP do programów CAD/ECAD potrafią wystawić ponad 200 narzędzi naraz (od rysowania pojedynczych łuków po kasowanie warstw miedzi). Powoduje to dwa groźne zjawiska:
1. **Degradacja precyzji modelu (Context Bloat)**: przeładowany opisami narzędzi LLM zaczyna mylić argumenty i jednostki.
2. **Ryzyko destrukcji żywej sesji**: przypadkowe wywołanie narzędzia zapisu na otwartym projekcie KiCad/Fusion potrafi uszkodzić układ ścieżek lub zawiesić aplikację.

W tym projekcie ([`build123d_mcp.py`](file:///Users/michalklos/Projects/ai/physical-factory/infra/mcp/build123d_mcp.py) — 6 narzędzi, [`kicad_mcp.py`](file:///Users/michalklos/Projects/ai/physical-factory/infra/mcp/kicad_mcp.py) — 7 narzędzi) zastosowano wzorzec **Thin Domain-Scoped Read-Only MCP**: agent może odpytać parametry, sprawdzić kolizje brył `solid_a & solid_b` w `mm` czy porównać sieci otwartej płytki KiCad z `icd.yaml`, ale nie ma zamontowanych żadnych narzędzi mutujących żywą sesję GUI (pilnuje tego test `tests/test_mcp_servers.py`).

### Silnik iteracji (`factory iterate`) i rejestr `spec/iterations.yaml`
Zobacz, jak działa [`factory/iterate/engine.py`](file:///Users/michalklos/Projects/ai/physical-factory/factory/iterate/engine.py):
1. Wykonuje `snapshot_product_metrics()` przed przebudową (masa, kolizje, wykorzystanie momentu, moc szczytowa, współczynnik bezpieczeństwa FEA, wynik SiL).
2. Porównuje bieżący `spec/icd.yaml` z wersją w `git HEAD` (`_flatten_diff`) i mapuje zmienione sekcje na **dotknięte etapy pipeline'u** (`_map_sections_to_stages_and_gates`):
   - Zmiana `mechanical_interfaces` uruchamia kaskadę etapów `{1, 2, 3, 6}`.
   - Zmiana `electrical_architecture` uruchamia `{1, 4, 5, 6}` **oraz** aktywuje bramkę HITL `commit_pcb_layout_for_high_current_or_rf_nets`!
   - Zmiana `verification_targets` uruchamia `{1, 2, 3, 4, 5, 6}` **oraz** aktywuje bramkę HITL `waive_drc_erc_or_fea_warning`!
3. Jeśli zmiana aktywuje bramkę HITL, a wywołujący nie przekazał jawnego zatwierdzenia `--approve-gate <nazwa>`, silnik rzuca `IterationApprovalRequiredError` (kod wyjścia `2`). Agent AI nie może sam sobie poluzować wymagań bezpieczeństwa!
4. Po przejściu etapów zapisuje pełny ślad audytowy (*Before / After delta* + uzasadnienie człowieka + skróty SHA-256) w pliku `spec/iterations.yaml`.

---

## Pytania kontrolne po Module 1
1. Co się stanie w Stage 2, jeśli ręcznie podmienisz plik `pan_yoke.step` eksportem z innego programu CAD, nie aktualizując skryptu `assembly.py`? *(Wskazówka: sprawdź krok 5 `rebuild_check` w `factory/mcad_checks/verify.py`).*
2. Dlaczego `GPIO 26–32` są wpisane na czarną listę `reserved_system_pins` w `pan_tilt_v01/spec/icd.yaml`? Co by się stało na fizycznym module `ESP32-S3-WROOM-1`, gdybyś podłączył do nich sterownik silnika?
3. Które dokładne zmiany w `spec/icd.yaml` wyzwalają blokadę `IterationApprovalRequiredError` w `factory/iterate/engine.py`?
