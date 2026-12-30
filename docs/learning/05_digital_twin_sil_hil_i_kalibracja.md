# Moduł 5: Digital Twin (`MuJoCo`, `Viser`, `MCAP`), Pętle SiL/HIL i Kalibracja Sim-to-Real

 „Digital Twin" to jedno z najbardziej nadużywanych haseł marketingowych w przemyśle — często nazywa się tak zwykłą animację 3D, która nie ma nic wspólnego z prawdziwym kodem sterownika ani równaniami fizyki. W **Physical Factory** Digital Twin jest **wykonywalnym bliźniakiem fizyczno-programowym**: napędza go ten sam skompilowany kod C11 firmware'u, ta sama geometria i bezwładność wyliczona z CAD oraz ten sam binarny kontrakt `Protobuf`, który płynie z fizycznego urządzenia.

---

## 1. Anatomia Modelu Fizycznego `robot.mjcf` (`MuJoCo`)

Otwórz wygenerowany plik [`products/pan_tilt_v01/artifacts/sim/robot.mjcf`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/artifacts/sim/robot.mjcf) oraz kompilator [`factory/sim/mjcf_compiler.py`](file:///Users/michalklos/Projects/ai/physical-factory/factory/sim/mjcf_compiler.py). Zwróć uwagę na 5 kluczowych decyzji modelowych:

1. **`inertiafromgeom="false"`**: Zakazujemy symulatorowi zgadywania masy z objętości siatek wizualnych! Zamiast tego każdy człon ma jawny tag `<inertial pos="..." mass="..." fullinertia="..."/>` wyliczony z prawdziwych gęstości materiałów (`Al 6061-T6`, `PETG-GF`, miedź/stal BLDC) i twierdzenia Steinera w Stage 2.
2. **Integrator `RK4` przy kroku `timestep="0.001000"` (`1000 Hz`)**: Metoda Rungego-Kutty 4. rzędu daje znacznie wyższą dokładność zachowania energii w nieliniowych układach wahadłowych (jak `cart_pole_v01`) niż domyślny półjawny integrator Eulera.
3. **Rozdzielenie siatek wizualnych od kolizyjnych przez maski bitowe `contype` i `conaffinity`**:
   - Siatki wizualne (`geom_vis_*`) mają `contype="0" conaffinity="0"` — wyglądają dokładnie jak części CAD ze śrubami i kieszeniami, ale fizyka kolizji całkowicie je ignoruje.
   - Niewidoczne otoczki wypukłe (`geom_col_*`, alfa `0.0`) mają `contype="1" conaffinity="1"` — tylko one biorą udział w detekcji zderzeń.
4. **Straty w złączach (`damping` i `frictionloss`)**:
   - `damping` modeluje opór lepki smaru w łożyskach i przekładni ($\tau_v = b \dot{q}$).
   - `frictionloss` w solverze więzów MuJoCo modeluje suche tarcie Coulomba ($\tau_c$), czyli minimalny moment potrzebny w ogóle do ruszenia osi z miejsca (*stiction / breakaway torque*).
5. **Obsługa złączy pasywnych (`actuated: false`)**: W `mjcf_compiler.py` (linie 419–431) tag `<motor>` w sekcji `<actuator>` powstaje wyłącznie dla złączy z `actuated == True`. Dzięki temu wahadło w `cart_pole_v01` swobodnie opada pod wpływem grawitacji `gravity="0 0 -9.81"`.

---

## 2. Zamknięta Pętla SiL (`Software-in-the-Loop`) i Macierz Fault Injection

Prześledź pętlę symulacji w [`products/pan_tilt_v01/evals/sil/sil_runner.py`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/evals/sil/sil_runner.py#L140-L235):

```mermaid
sequenceDiagram
    participant PY as pytest / sil_runner.py
    participant C as libpan_tilt_core.so (C11 Firmware)
    participant MJ as MuJoCo (robot.mjcf @ 1000 Hz)
    participant MCAP as sil_step_response.mcap (50 Hz)

    loop Co 1 ms (1200 kroków = 1.2 s)
        MJ->>PY: data.qpos (rad), data.qvel (rad/s)
        PY->>C: ctypes.byref(PanTiltInputs) [konwersja rad -> deg + ewentualny Fault]
        C->>PY: PanTiltOutputs (pan_torque_nm, tilt_torque_nm, active_fault, safety_enabled)
        PY->>MJ: data.ctrl[0..1] = wyliczone momenty (lub 0 Nm przy safety_enabled=false)
        MJ->>MJ: mujoco.mj_step(model, data) [całkowanie RK4]
        opt Co 20 kroków (50 Hz)
            PY->>MCAP: TelemetryFrame (Protobuf)
        end
    end
```

### Co testuje Stage 6 poza „ładnym ruchem"?
W inżynierii systemów krytycznych scenariusz nominalny (`EVAL-NOM-01..03`) to zaledwie połowa testów. Prawdziwą wartość produkcyjną buduje **Macierz Wstrzykiwania Błędów (`Fault Injection`)** oraz **Randomizacja Domeny (`Domain Randomization`, `R-09`)**:
- **`EVAL-FLT-01` (Hard Stall / Jam)**: W trakcie ruchu skrypt zamraża prędkość osi w MuJoCo / podaje prąd zwarcia i mierzy z dokładnością do `1 ms`, czy firmware wystawił `FAULT_JOINT_JAM_OVERCURRENT` i zdjął moment w czasie `<= 20 ms`.
- **`EVAL-FLT-02..04`**: Symuluje błędy CRC na `SPI`, zapad napięcia `24 V -> 19.5 V` (*brownout*) oraz urwanie kabla `CAN` (brak `heartbeat_valid` przez `> 250 ms`).
- **`EVAL-FLT-05` (`+20% Payload & Parameter Variance`)**: Kompiluje tymczasowy model MJCF z ładunkiem `0.60 kg` oraz przeskalowanym o `+20%` tarciem i tłumieniem, sprawdzając czy regulator nie wpada w niestabilne oscylacje i nie wyzwala fałszywych alarmów (*false positives*).

### `fast_loop` (`ctypes`) vs. `fidelity_loop` (`qemu-system-xtensa` / `Renode`)
Przeczytaj studium kompromisów w [`context/phase2/phase_2_emulation_and_spec_review.md`](file:///Users/michalklos/Projects/ai/physical-factory/context/phase2/phase_2_emulation_and_spec_review.md):
- **`fast_loop` (obecna bramka PR)**: kompiluje kod C11 na procesor hosta (`x86_64`/`arm64`). Działa błyskawicznie, ale **nie testuje** konfiguracji rejestrów peryferiów `ESP32-S3`, wyścigów przerwań FreeRTOS ani przepełnienia stosu wątków na rdzeniu Xtensa LX7.
- **`fidelity_loop`**: uruchamia prawdziwy plik wykonywalny `app.elf` skompilowany dla `ESP32-S3` w emulatorze instrukcji procesora (`qemu-system-xtensa` utrzymywanym przez Espressif lub `Renode` dla układów ARM STM32 / RISC-V ESP32-C6). To naturalny kolejny krok dla nocnych testów integracyjnych.

---

## 3. Interaktywny Bliźniak 3D (`Viser`), Logi `.mcap` (`Lichtblick`) i Chmura (`FastAPI`)

W Fazie 2 projekt celowo odrzucił budowę własnego frontendu React + Three.js od zera (`P2-D01`) na rzecz dwóch standardów używanych dziś w najlepszych laboratoriach robotycznych świata:

### A. `Viser` (`cloud/twin/viser_twin.py`) — Żywa scena 3D i konsola operatora
Otwórz [`cloud/twin/viser_twin.py`](file:///Users/michalklos/Projects/ai/physical-factory/cloud/twin/viser_twin.py). Zobacz, jak działa ten skrypt bez ani jednej linijki JavaScriptu:
1. Wczytuje siatki `.stl` w `trimesh`, przeskalowuje z `mm` na `m` (`mesh.apply_scale(0.001)`) i koloruje według materiału.
2. Buduje hierarchiczne drzewo układów współrzędnych `/base/JNT_pan_z/JNT_tilt_y` bezpośrednio z listy `kinematic_chain.joints` w `icd.yaml`.
3. Zwróć uwagę na przesunięcie części potomnych: `position=(-j_orig[0], -j_orig[1], -j_orig[2])`. Dlaczego z minusem? Ponieważ części w `assembly.py` są wyeksportowane we **współrzędnych globalnych złożenia**, więc po podpięciu ich pod ramkę złącza położoną w `j_orig` musimy cofnąć ich początek o `-j_orig`, aby oś obrotu przechodziła dokładnie przez środek łożyska!
4. W każdej klatce wizualizacji (`60 Hz`) wykonuje `sim_steps_per_frame = 17` kroków fizyki i regulatora C11 (`1000 Hz`), a następnie obraca ramki 3D w przeglądarce za pomocą **kwaternionu jednostkowego** wyliczonego z osi $\hat{u} = (u_x, u_y, u_z)$ i kąta obrotu $\theta$ (`_quat_from_axis_angle`):

$$
\mathbf{q} = (w, x, y, z) = \left(\cos\frac{\theta}{2},\ u_x\sin\frac{\theta}{2},\ u_y\sin\frac{\theta}{2},\ u_z\sin\frac{\theta}{2}\right)
$$

Dlaczego w grafice 3D i robotyce używamy kwaternionów zamiast kątów Eulera (Roll-Pitch-Yaw)? Ponieważ kąty Eulera cierpią na zjawisko **blokady gimbala (*Gimbal Lock*)** przy pochyleniu o $90^\circ$ oraz zależą od kolejności osi (`XYZ` vs `ZYX`), podczas gdy kwaternion reprezentuje każdy obrót w 3D jednoznacznie i bez osobliwości!

### B. Kontener `.mcap` i `Lichtblick` / `Foxglove` (`cloud/twin/mcap_logger.py`)
Plik `.mcap` to współczesny przemysłowy standard zapisu danych z robotów (następca `rosbag` z ROS 1). `PanTiltMcapRecorder` zapisuje do jednego zindeksowanego pliku binarnego zarówno definicję schematu `Protobuf`, jak i strumień wiadomości ze znacznikami czasu w nanosekundach (`log_time_ns`), co pozwala przewijać klatka po klatce przebiegi momentów, napięć i błędów po testach SiL lub HIL.

### C. Serwis Chmurowy `FastAPI` (`cloud/app/main.py`)
Wystawia dwa wzorce komunikacji z urządzeniem brzegowym:
- **REST/HTTP** (`POST /api/v1/telemetry/protobuf` z nagłówkiem `application/x-protobuf` oraz `POST /api/v1/command`) — do prostego przesyłania paczek i integracji z panelami operatorskimi.
- **Dwukierunkowy WebSocket** (`WS /ws/control`) — urządzenie wysyła binarną ramkę `TelemetryFrame`, a serwer w odpowiedzi po tym samym otwartym gnieździe TCP odsyła zserializowaną binarną ramkę `CommandFrame`, minimalizując narzut nagłówków HTTP i opóźnienia sieciowe.

---

## 4. HIL (`Hardware-in-the-Loop`) i Matematyka Kalibracji Sim-to-Real (`R-09`)

Największym rozczarowaniem początkujących robotyków jest sytuacja, w której regulator idealnie nastrojony w symulatorze zaczyna wpadać w drgania (*limit cycle*) lub nie dochodzi do celu na prawdziwym robocie (**Sim-to-Real Gap**). Głównym winowajcą jest zazwyczaj nieznane tarcie w przekładniach, łożyskach i uszczelnieniach oraz opór skręcanej wiązki kablowej.

Otwórz [`factory/sim/calibrate.py`](file:///Users/michalklos/Projects/ai/physical-factory/factory/sim/calibrate.py) — zobaczysz tam czystą matematykę **identyfikacji parametrów fizycznych ze stanowiska HIL**:

1. Na fizycznym stanowisku (`factory eval hil --human-approved-hil`) napęd wykonuje przejazdy ze stałymi prędkościami $\dot{q}_k$ w obu kierunkach. Po odjęciu znanego momentu bezwładności i grawitacji zostaje zmierzony moment oporu ruchu $y_k = \tau_{\text{fric},k}$.
2. Zakładamy fizyczny model tarcia lepkiego ($b$) + suchego tarcia Coulomba ($\tau_c$):

$$
y_k \approx b \dot{q}_k + \tau_c \operatorname{sgn}(\dot{q}_k)
$$

3. Chcemy znaleźć takie $b \ge 0$ i $\tau_c \ge 0$, które minimalizują sumę kwadratów błędów $\sum_{k=1}^N \left(y_k - b\dot{q}_k - \tau_c s_k\right)^2$, gdzie $s_k = \operatorname{sgn}(\dot{q}_k)$. Przyrównując pochodne cząstkowe po $b$ i $\tau_c$ do zera, otrzymujemy **układ dwóch równań normalnych ($2 \times 2$)**:

$$
\begin{bmatrix}
\sum \dot{q}_k^2 & \sum \dot{q}_k s_k \\
\sum \dot{q}_k s_k & \sum s_k^2
\end{bmatrix}
\begin{bmatrix}
b \\
\tau_c
\end{bmatrix}
=
\begin{bmatrix}
\sum \dot{q}_k y_k \\
\sum s_k y_k
\end{bmatrix}
$$

4. W `calibrate.py` (linie 59–66) wyznacznik tej macierzy to `det = s_vv * s_ss - s_vs * s_vs`, a wzory Cramera dają dokładne estymaty `damping` i `friction` wraz z błędem średniokwadratowym `RMSE`! Wpisanie tych zmierzonych liczb z powrotem do `spec/icd.yaml` (`estimated_damping_nm_s_rad`, `estimated_friction_nm`) zamyka pętlę **Real-to-Sim**, dzięki czemu Digital Twin zaczyna zachowywać się jak fizyczny egzemplarz na biurku!

---

## Pytania kontrolne po Module 5
1. Dlaczego w `calibrate.py` odrzucamy próbki o bardzo małej prędkości `abs(qd) < min_speed_rad_s` (`0.05 rad/s`) oraz wymagamy przejazdów z kilkoma różnymi prędkościami (co oznacza `abs(det) < 1e-12`)?
2. Zjawisko **Stribecka**: w rzeczywistych mechanizmach tarcie statyczne spoczynku ($\tau_{\text{static}}$ przy $\dot{q}=0$) bywa wyższe niż tarcie kinetyczne Coulomba w ruchu ($\tau_c$). Jaki efekt wywołuje to w regulatorze PID z członem całkującym w pobliżu celu (*stick-slip hunting*)?
3. Dlaczego w `viser_twin.py` dla `cart_pole_v01` na starcie symulacji ustawiamy `data.qpos[idx] = math.radians(5.0)` na pasywnym złączu wahadła? Co by robił idealny symulator numeryczny przy dokładnie `0.000000 rad`?
