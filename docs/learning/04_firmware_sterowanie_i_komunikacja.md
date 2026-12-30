# Moduł 4: Embedded Firmware, Teoria Sterowania (PID vs LQR), FOC i Protokoły Binarne

Ten moduł wyjaśnia całą warstwę oprogramowania wbudowanego i komunikacji w projekcie: od izolacji sprzętowej (HAL), przez dwa fundamentalnie różne algorytmy regulacji (`PID + Gravity Feedforward` w gimbalu oraz `LQR` w wahadle odwróconym), zasadę działania 3-fazowej komutacji wektorowej `FOC`, aż po magistrale sprzętowe (`CAN 2.0B`, `SPI`, `I2C`) i bezstertową serializację binarną `Protobuf (proto3)`.

---

## 1. Izolacja HAL (`hal_isolation: mandatory`) — Jak testować kod MCU bez MCU?

Otwórz [`factory/software_checks/verify.py`](file:///Users/michalklos/Projects/ai/physical-factory/factory/software_checks/verify.py#L22-L81). Funkcja `check_hal_isolation` skanuje każdy plik `.c/.h` wewnątrz `firmware/src/` i **blokuje kompilację**, jeśli znajdzie tam jakikolwiek `#include` specyficzny dla mikrokontrolera (`esp_*`, `freertos/*`, `driver/*`, `soc/*`, `Arduino.h`, a nawet `icd_pins.h`!).

```mermaid
flowchart TD
    CORE["firmware/src/*_controller.c (Czysty C11: prawa regulacji + maszyna stanów Safety + icd_limits.h)"]
    WIRE["firmware/generated/telemetry_wire.c (Czysty C11: bezstertowy kodek Proto3)"]

    subgraph HOST["Środowisko Host / CI (env:native -> .so / .dylib)"]
        MOCK["firmware/hal/host_mock/sil_bridge.c (C-ABI dla Pythona ctypes)"]
        MJ["MuJoCo Physics Engine (1000 Hz)"]
        MOCK <--> MJ
    end

    subgraph TARGET["Środowisko Docelowe (env:esp32s3 -> app.elf)"]
        ESP["firmware/hal/esp32s3/hal_drivers.c + app_main.c (ESP-IDF: MCPWM, SPI2, I2C0, TWAI0, GPIO, icd_pins.h)"]
        HW["Fizyczna płytka PCB + Silniki BLDC"]
        ESP <--> HW
    end

    CORE --> MOCK
    WIRE --> MOCK
    CORE --> ESP
    WIRE --> ESP
```

**Dlaczego to jest wzorzec produkcyjny klasy Tier-1?**
Gdy logika regulatora i blokad bezpieczeństwa przyjmuje wyłącznie czystą strukturę wejść fizycznych (`const pan_tilt_inputs_t *in` w jednostkach SI) i zapisuje wyjścia (`pan_tilt_outputs_t *out`), ten sam skompilowany kod C11 z flagami `-Wall -Wextra -Werror` wykonuje w CI tysiące kroków symulacji i wstrzykiwania awarii w mniej niż 2 sekundy (`R-10`, `D-05`).

---

## 2. Dwa Paradygmaty Sterowania w Projekcie

### A. Układ w pełni aktowany: `pan_tilt_v01` — PID + Kompensacja Grawitacji + Conditional Anti-Windup

Otwórz [`products/pan_tilt_v01/firmware/src/pan_tilt_controller.c`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/firmware/src/pan_tilt_controller.c#L178-L214). Gimbal ma 2 stopnie swobody i 2 niezależne napędy. Przyjrzyj się równaniu sterowania dla osi pochylenia (*Tilt*):

$$
\tau_{\text{tilt}} = \underbrace{-0.24 \sin(\theta_{\text{tilt}})}_{\text{Gravity Feedforward}} + \underbrace{K_p e}_{\text{Człon P}} + \underbrace{K_i \int e\,dt}_{\text{Człon I}} - \underbrace{K_d \dot{\theta}_{\text{tilt}}}_{\text{Tłumienie od prędkości (D on PV)}}
$$

Zwróć uwagę na **trzy kluczowe detale inżynierskie**, które odróżniają ten kod od naiwnego podręcznikowego PID:

1. **Różniczkowanie zmiennej procesowej (`-Kd * vel`), a nie błędu (`Kd * d(err)/dt`)**:
   - Gdy operator zmienia wartość zadaną skokowo z $0^\circ$ na $+45^\circ$, pochodna błędu $\frac{de}{dt}$ w pierwszym takcie wynosi $\frac{45^\circ}{0.001\text{ s}} = 45\,000^\circ/\text{s}$ (*Derivative Kick*), co powoduje gigantyczne uderzenie momentu! Użycie bezpośrednio zmierzonej prędkości kątowej $-\dot{\theta}$ daje czyste fizyczne **wirtualne tłumienie lepkie** bez szpilki przy zmianie setpointu.
2. **Sprzężenie wyprzedzające od grawitacji (*Gravity Feedforward*)**:
   - Bez członu $-0.24 \sin(\theta)$ utrzymanie kamery pod kątem $+45^\circ$ wymagałoby, aby cały stały moment grawitacji wypracował człon całkujący $K_i \int e\,dt$ (co spowalnia dochodzenie do celu i powoduje asymetrię góra/dół). Feedforward podaje znany z fizyki moment od razu, zostawiając członowi całkującemu jedynie korektę drobnych błędów modelu (np. $+20\%$ cięższej kamery!).
3. **Warunkowe całkowanie (*Conditional Integration Anti-Windup*)**:
   ```c
   if (fabsf(tilt_err_deg) < 6.0f) {
       ctrl->tilt_integral = clampf(ctrl->tilt_integral + tilt_err_rad * dt, -0.04f, 0.04f);
   } else {
       ctrl->tilt_integral *= 0.90f;
   }
   ```
   Podczas dużego przelotu (np. z $0^\circ$ do $90^\circ$) napęd i tak jedzie z maksymalnym dopuszczalnym momentem (`clampf(..., -max_tau, max_tau)`). Gdyby integrator sumował błąd przez całe 400 ms lotu, „nakręciłby się" (*integrator windup*) i po minięciu $90^\circ$ pchałby oś dalej, powodując ogromne przeregulowanie! Tutaj integrator włącza się dopiero w strefie dokładnego domykania błędu ($|e| < 6^\circ$).

---

### B. Układ niedoaktowany i niestabilny: `cart_pole_v01` — Regulator Stanu LQR

Otwórz [`products/cart_pole_v01/firmware/src/cart_pole_controller.c`](file:///Users/michalklos/Projects/ai/physical-factory/products/cart_pole_v01/firmware/src/cart_pole_controller.c#L140-L184). Tutaj mamy **2 stopnie swobody** (pozycja wózka $x$ oraz kąt odchylenia wahadła od pionu $\theta$), ale **tylko 1 silnik** napędzający wózek siłą $F$ (`actuated: false` na złączu `pendulum`)!

Dlaczego pojedynczy regulator PID tutaj zawiedzie? Ponieważ musisz **jednocześnie** utrzymać wahadło w pionie ($\theta \to 0$) oraz doprowadzić wózek do zadanej pozycji na szynie ($x \to x_{\text{ref}}$). Jest to układ **nieminimalnofazowy**: aby przesunąć wózek w prawo ($+X$) z utrzymaniem równowagi, regulator musi na ułamek sekundy szarpnąć wózkiem **w lewo ($-X$)**, żeby pręt pochylił się w prawo, a dopiero potem pojechać w prawo, „podpierając" pochylony pręt!

W pobliżu górnego położenia równowagi ($\sin\theta \approx \theta$, $\cos\theta \approx 1$) zlinearyzowany układ ma wektor stanu $\mathbf{x} = [x - x_{\text{ref}},\ \dot{x},\ \theta,\ \dot{\theta}]^T$ i równanie $\dot{\mathbf{x}} = \mathbf{A}\mathbf{x} + \mathbf{B}u$. **LQR (*Linear Quadratic Regulator*)** wyznacza optymalny wektor wzmocnień $\mathbf{K}$, minimalizujący kwadratowy wskaźnik jakości:

$$
J = \int_0^\infty \left( \mathbf{x}^T \mathbf{Q} \mathbf{x} + R u^2 \right) dt
$$

gdzie macierz $\mathbf{Q}$ karze za odchylenie kąta i pozycji, a skalar $R$ karze za zużycie siły silnika. Rozwiązanie równania Riccatiego daje proste, błyskawiczne prawo sprzężenia od pełnego stanu (z małym członem całkującym dla eliminacji tarcia statycznego wózka):

$$
F = k_x (x - x_{\text{ref}}) + k_{\dot{x}} \dot{x} + k_\theta \theta + k_{\dot{\theta}} \dot{\theta} + k_i \int (x - x_{\text{ref}})\,dt
$$

Sprawdź znaki fizyczne w kodzie (`cart_pole_controller.c`, linia 173): gdy pręt przechyla się w stronę $+X$ ($\theta > 0$), człon $+56.0 \cdot \theta$ zadaje dodatnią siłę $+F$, przyspieszając wózek w stronę $+X$, aby „wjechać pod uciekający wierzchołek wahadła"!

Zwróć też uwagę na zabezpieczenie **Catch-Basin Guard** (linia 157):
```c
if (fabsf(in->pend_pos_deg) > 45.0f) {
    out->cart_force_n = clampf(-8.0f * xd_m_s, -6.0f, 6.0f);
    return;
}
```
Linearyzacja LQR obowiązuje tylko dla małych i średnich kątów. Gdyby ktoś przewrócił pręt poza $45^\circ$, liniowe prawo LQR zażądałoby pełnej siły i wbiło wózek z maksymalną prędkością w koniec szyny! Zamiast tego powyżej $45^\circ$ sterownik rezygnuje z balansowania i przechodzi w bezpieczne hamowanie prędkości wózka (`-8.0 * xd`).

---

## 3. Jak Moment z Regulatora Staje Się Prądem w Silniku BLDC? (3-Phase FOC)

W symulacji `MuJoCo` wyjście regulatora `pan_torque_nm` trafia bezpośrednio do idealnego aktuatora `<motor>`. Na fizycznej płytce z układem **TI `DRV8316`** i peryferium **`ESP32-S3 MCPWM`** (`control_mode: 3phase_foc_mcpwm`, `25 kHz`) zamiana zadanego momentu $\tau_{\text{ref}}$ na ruch wirnika wymaga pętli **FOC (*Field-Oriented Control*)**:

1. **Zadany prąd osi kwadraturowej**: Moment silnika BLDC zależy liniowo od prądu prostopadłego do strumienia magnesów trwałych wirnika: $I_{q,\text{ref}} = \frac{\tau_{\text{motor,ref}}}{K_t}$ (gdzie $\tau_{\text{motor,ref}} = \frac{\tau_{\text{joint}}}{N \cdot \eta}$). Zadany prąd osi podłużnej $I_{d,\text{ref}} = 0$ (chyba że stosujemy osłabianie pola przy bardzo wysokich obrotach).
2. **Pomiar kąta i prądów**: Z enkodera absolutnego `AS5048A` odczytujemy kąt mechaniczny $\theta_m$, mnożymy przez liczbę par biegunów $P$ uzyskując kąt elektryczny $\theta_e = P \cdot \theta_m$ (po wcześniejszej kalibracji offsetu zera elektrycznego!). Z wbudowanych wzmacniaczy prądowych `DRV8316` (`PAN_ISENSE_ADC`) mierzymy prądy fazowe $I_a, I_b, I_c$ (gdzie $I_a + I_b + I_c = 0$).
3. **Transformacja Clarke ($\alpha\beta$) i Parka ($dq$)**: Przeliczamy trzy zmienne w czasie prądy sinusoidalne ze stacjonarnego stojana do układu wirującego razem z wirnikiem:
   - Clarke: $(I_a, I_b, I_c) \to (I_\alpha, I_\beta)$
   - Park (obrót o $\theta_e$): $(I_\alpha, I_\beta) \to (I_d, I_q)$ — w stanie ustalonym $I_d$ i $I_q$ są wartościami **stałymi (DC)**!
4. **Dwa szybkie regulatory PI prądu (25 kHz)** wyliczają napięcia $V_d, V_q$, które przez **odwrotną transformację Parka** i **modulację wektorową SVPWM (*Space Vector PWM*)** ustawiają wypełnienia trzech kanałów `PWM_A`, `PWM_B`, `PWM_C` układu `DRV8316`.

---

## 4. Inżynieria Bezpieczeństwa: Maszyna Stanów Safety Interlocks

Przeanalizuj kolejność sprawdzania warunków w [`pan_tilt_step`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/firmware/src/pan_tilt_controller.c#L62-L176):

1. **Hierarchia priorytetów**: `Hardware E-Stop` (`<= 5 ms`) → `Encoder SPI Dropout / Frozen Angle` (`<= 10 ms`) → `Bus Brownout < 21.6 V` (`<= 15 ms`) → `PCB Thermal > 85 °C` → `Overcurrent / Mechanical Stall` (`<= 20 ms`) → `CAN Heartbeat Watchdog` (`> 250 ms`).
2. **Błędy zatrzaskiwane (`latching: true`) vs. niezatrzaskiwane (`latching: false`)**:
   - Jeśli zadziała nadprąd lub wypadnie enkoder, silnik wyłącza moment (`safety_enabled = false`). Nawet gdy prąd spadnie w następnej milisekundzie do zera (bo wyłączyłeś silnik!), układ **nie ma prawa sam ruszyć z powrotem** (wpadłby w niszczący cykl załącz-wyłącz zwany *hiccuping*). Błąd pozostaje zatrzaśnięty w `ctrl->latched_fault` aż do jawnej komendy operatora `clear_latched_faults = true` przy zdrowym sprzęcie.
   - Natomiast `FAULT_CAN_HEARTBEAT_TIMEOUT` ma `latching: false`, dzięki czemu po przywróceniu cyklicznej komunikacji z masterem węzeł może płynnie wznowić pracę (lub w systemach wyższej klasy bezpieczeństwa wymaga ponownego przejścia przez stan `DISABLED -> ACTIVE`).
3. **Detekcja zakleszczenia mechanicznego bez czujnika momentu (`jam_ms`)**:
   - Nawet jeśli prąd nie przekroczył jeszcze progu bezpiecznika, kombinacja trzech warunków: *duży uchyb ($>10^\circ$) + prawie zerowa prędkość ($<1.5^\circ/\text{s}$) + wysoki zadany moment ($>0.35\text{ Nm}$) utrzymująca się przez `15 ms`* niezawodnie wykrywa zablokowanie mechanizmu o przeszkodę i odcina zasilanie przed przegrzaniem uzwojeń!

---

## 5. Protokoły Sprzętowe i Bezstertowy Kodek Binarny `Proto3`

### Magistrale na płytce PCB
- **`SPI` (`4 MHz`, `AS5048A`)**: Synchroniczna magistrala pełnodupleksowa (`SCK`, `MOSI`, `MISO` + osobna linia `CS_N` dla każdego układu). Enkoder `AS5048A` wysyła 16-bitowe słowo: bit `15` to bit parzystości parzystej (*even parity* — weryfikowany w funkcji [`as5048a_strip_parity`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/firmware/hal/esp32s3/hal_drivers.c#L16-L23)), bit `14` to flaga błędu komendy, a bity `13..0` to surowy kąt $0..16383$ ($360^\circ / 16384 \approx 0.022^\circ$).
- **`I2C` (`400 kHz Fast-Mode`, `INA226 @ 0x40`, `TMP117 @ 0x48`)**: Dwukierunkowa magistrala *open-drain* (`SDA`, `SCL`), wymagająca zewnętrznych rezystorów podciągających do `3.3 V`. Służy do wolniejszej telemetrii systemowej (napięcie/prąd szyny i temperatura laminatu).
- **`CAN 2.0B` (`500 kbps`, kontroler `TWAI0` + transceiver `SN65HVD230`)**: Odporna na zakłócenia magistrala różnicowa (`CAN_H - CAN_L`) z niedestrukcyjnym arbitrażem bitowym po identyfikatorze wiadomości (niższy ID, np. `0x100` dla komend hosta / E-Stopu, ma wyższy priorytet na linii niż telemetria `0x200`). *(Krytyczne ograniczenie długości pola danych DLC=8 bajtów w CAN 2.0B omawiamy szczegółowo w Module 6!).*

### Jak działa binarny format `Protobuf (proto3)` w `telemetry_wire.c`?
Otwórz wygenerowany plik [`products/pan_tilt_v01/firmware/generated/telemetry_wire.c`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/firmware/generated/telemetry_wire.c). W systemach embedded nie używamy JSON-a (zbyt duży rozmiar, wolne parsowanie tekstowe `snprintf`/`strtof`) ani dynamicznej alokacji `malloc` (fragmentacja sterty po kilku dniach pracy ciągłej prowadzi do resetu MCU).

Format `Proto3` to strumień par **`[Tag] [Wartość]`**:
1. **Tag** to pojedynczy `Varint` powstający ze wzoru: `(field_number << 3) | wire_type`:
   - `wire_type = 0` (**Varint**): liczby całkowite `uint32`, `uint64`, `bool`, `enum`. Kodowanie `pb_write_varint` zapisuje po 7 bitów liczby w każdym bajcie, a najstarszy 8. bit (`0x80`) oznacza „czytaj kolejny bajt". Małe liczby (np. `mode = 1`) zajmują tylko **1 bajt** zamiast 4 lub 8!
   - `wire_type = 5` (**32-bit fixed**): liczby zmiennoprzecinkowe `float` IEEE-754 zapisane zawsze na 4 bajtach w porządku *little-endian* (`pb_write_float`).
   - `wire_type = 2` (**Length-delimited**): zagnieżdżone wiadomości (np. `JointState pan` o numerze pola `4`). Najpierw kodujemy pola składowe do małego bufora na stosie `uint8_t sub_buf[48]`, a potem wypisujemy tag `(4 << 3) | 2 = 0x22`, długość `sub.pos` jako `Varint` oraz surowe bajty pod-wiadomości!
2. **Semantyka wartości domyślnych Proto3**: Zauważ `if (val == 0U) return;` w enkoderze — w `proto3` pola równe `0` / `0.0f` / `false` nie są w ogóle wysyłane po kablu, a dekoder po drugiej stronie inicjalizuje strukturę zerami (`memset(out_cmd, 0, sizeof(*out_cmd))`). Stage 5 udowadnia w teście [`_verify_c_python_proto3_roundtrip`](file:///Users/michalklos/Projects/ai/physical-factory/factory/software_checks/verify.py#L183-L280), że ten 200-liniowy kodek C jest w 100% kompatybilny bitowo z oficjalną biblioteką Google `protobuf` w Pythonie!

---

## Pytania kontrolne po Module 4
1. Co się stanie w `pan_tilt_controller.c`, jeśli odwrócisz znak przewodu jednej fazy silnika lub kierunek zliczania enkodera `AS5048A` na fizycznym stanowisku? Jak bezpiecznie testuje się kierunek enkodera i silnika podczas pierwszego uruchomienia (*bring-up*)?
2. Oblicz w pamięci: jaki bajt w zapisie szesnastkowym ma tag Protobuf dla pola `float bus_voltage_v = 6;`? *(Wskazówka: `field_number = 6`, dla typu `float` `wire_type = 5`, oblicz `(6 << 3) | 5`).*
3. Dlaczego w `cart_pole_controller.c` wszystkie cztery składowe stanu ($x, \dot{x}, \theta, \dot{\theta}$) mają ten sam znak `+` w sumie `u_raw`? Sprawdź zachowanie układu przy małym wychyleniu $+\theta$ oraz przy przesunięciu wózka $+x$ poza $x_{\text{ref}}$!
