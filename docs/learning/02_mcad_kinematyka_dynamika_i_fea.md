# Moduł 2: Code-CAD (`build123d`), Kinematyka, Dynamika Odwrotna i MES/FEA (`CalculiX`)

Ten moduł przeprowadzi Cię przez pełny łańcuch inżynierii mechanicznej w fabryce: od parametrycznego kodu Python generującego bryły 3D, przez wyliczanie tensorów bezwładności i dynamiki wieloczłonowej w `MuJoCo`, aż po analizę wytrzymałościową metodą elementów skończonych (`Gmsh` + `CalculiX`), w tym szczegółowe omówienie pliku [`pan_yoke_stall.inp`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/artifacts/fea/pan_yoke_stall.inp).

---

## 1. Reprezentacja Geometrii: B-Rep (`STEP`) vs. Mesh (`STL`) vs. Convex Hull (`COL_*.stl`)

W katalogu [`products/pan_tilt_v01/artifacts/mcad/`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/artifacts/mcad/mass_properties.json) znajdziesz trzy różne formaty plików dla tych samych części. Każdy z nich służy do czegoś zupełnie innego:

| Format | Reprezentacja matematyczna | Do czego służy w fabryce? |
| :--- | :--- | :--- |
| **`.step` (ISO 10303 AP214/AP242)** | **B-Rep (Boundary Representation)**: dokładne równania analityczne płaszczyzn, walców, torusów i krzywych NURBS z jądra **OpenCASCADE (OCP)**. Walec o promieniu `12.0 mm` jest matematycznie idealnym walcem, nie wielokątem. | Produkcja CNC / formy wtryskowe, dokładne operacje Boole'a sprawdzania przenikania brył (`solid_a & solid_b`), generowanie siatki czworościennej 3D w `Gmsh` pod FEA. |
| **`.stl` / `.glb`** | **Siatka powierzchniowa (Triangle Mesh)**: aproksymacja powierzchni bryły tysiącami trójkątów (teselacja). | Wizualizacja 3D w `MuJoCo` (`vis_<part>`) oraz w przeglądarkowym Digital Twinie `Viser`. |
| **`COL_*.stl`** | **Otoczka wypukła (Convex Hull)** wygenerowana przez `trimesh.convex.convex_hull` (`R-08`, `SC-02`). | Błyskawiczna i stabilna numerycznie detekcja kolizji w `MuJoCo` (algorytm GJK/EPA działa o rzędy wielkości szybciej i pewniej na bryłach wypukłych niż na wklęsłych siatkach z setkami otworów pod śruby). |

> [!WARNING]
> **Pułapka otoczki wypukłej (`Convex Hull`)!** Otoczka wypukła to jakby „owinięcie detalu folią stretch" — **zasklepia wszystkie wklęsłości i otwory przelotowe**! Zobacz jak poradzono sobie z tym w `pan_tilt_v01`: gdybyś owinął U-kształtne jarzmo `pan_yoke` jedną otoczką wypukłą, przestrzeń między lewym a prawym ramieniem zostałaby wypełniona i `tilt_bracket` znajdujący się w środku ciągle zgłaszałby kolizję! Dlatego w `mjcf_compiler.py` bezpośrednie pary rodzic–dziecko są wyłączone z kontaktów (`<exclude body1="pan_yoke" body2="tilt_bracket"/>`), natomiast w bardziej złożonych mechanizmach wklęsłe części rozbija się na sumę kilku brył wypukłych (*Convex Decomposition*, np. algorytmem `CoACD` lub `V-HACD`).

### Dlaczego zakazano dwukierunkowej synchronizacji GUI CAD ↔ Python? (`R-02`)
W `build123d` bryła powstaje jako drzewo operacji w kodzie Pythona (`extrude`, `fillet`, `Mode.SUBTRACT`). W klasycznym GUI CAD klikasz myszką w konkretną krawędź (np. `Edge_47`), aby dodać zaokrąglenie. Jeśli zmienisz parametr wyżej w drzewie (np. dodasz otwór), jądro geometryczne przenumerowuje ściany i krawędzie (**Topological Naming Problem**), a arbitralnej zmiany z GUI nie da się jednoznacznie przetłumaczyć z powrotem na czysty kod parametryczny AST Pythona. Stąd decyzja **`D-01`**: `build123d` jest jedynym właścicielem części customowych (przepływ jednokierunkowy `icd_params.json -> assembly.py -> STEP`).

---

## 2. Jak czytać kod `build123d` (`assembly.py`)

Otwórz [`products/pan_tilt_v01/mcad/pan_tilt/assembly.py`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/mcad/pan_tilt/assembly.py#L61-L240). Zwróć uwagę na kluczowe konstrukcje:
1. **Parametryzacja z `icd_params.json`**: żaden wymiar sprzęgający (wysokość osi Pan `65.0 mm`, offset Pan–Tilt `50.0 mm`, rozstaw śrub PCB `62.0 mm`, kanał kablowy `Ø24 mm`) nie jest magiczną liczbą — pochodzi ze słownika `params`.
2. **Menedżery kontekstu `BuildPart` → `BuildSketch` → `Locations` / `GridLocations` / `PolarLocations`**:
   - Najpierw wybierasz płaszczyznę szkicu 2D (np. `b3d.Plane.XY.offset(body_h)`), rysujesz profile 2D (`RectangleRounded`, `Circle`), a potem wyciągasz je w 3D (`b3d.extrude(amount=..., mode=b3d.Mode.ADD | b3d.Mode.SUBTRACT)`).
3. **Klasyczna pułapka układu współrzędnych `Plane.XZ` w OpenCASCADE** (zobacz komentarz w linii 191 [`assembly.py`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/mcad/pan_tilt/assembly.py#L190-L198)!):
   - W układzie prawoskrętnym dla płaszczyzny `XZ` oś pozioma szkicu to $+X$, oś pionowa szkicu to $+Z$, więc wektor normalny $\hat{X} \times \hat{Z} = -\hat{Y}$ wskazuje w stronę **$-Y$**! Dlatego przesunięcie płaszczyzny do współrzędnej $Y = +y_{\text{start}}$ wymaga `Plane.XZ.offset(-y_start)`. To doskonały przykład, dlaczego w Stage 2 sprawdzamy BBox, przenikanie brył (`base_solid & pcb_solid`) oraz renderujemy widok 3D, zamiast ufać wyobraźni przestrzennej AI!

---

## 3. Od Bryły 3D do Dynamiki: Środek Masy, Tensor Bezwładności i Twierdzenie Steinera

Aby symulator fizyki (`MuJoCo`) policzył prawdziwe momenty sił i przyspieszenia kątowe, sama siatka trójkątów `.stl` nie wystarczy — symulator musi znać **rozkład masy** każdego członu kinematycznego (`link`).

### Pełny Tensor Bezwładności $3 \times 3$
W ruchu obrotowym 3D odpowiednikiem masy $m$ jest symetryczna macierz (tensor) momentu bezwładności $\mathbf{I} \in \mathbb{R}^{3 \times 3}$ względem środka masy:

$$
\mathbf{I}_{\text{CoM}} =
\begin{bmatrix}
I_{xx} & I_{xy} & I_{xz} \\
I_{xy} & I_{yy} & I_{yz} \\
I_{xz} & I_{yz} & I_{zz}
\end{bmatrix}
$$

- **Wyrazy diagonalne ($I_{xx}, I_{yy}, I_{zz}$)**: opór bryły przeciwko przyspieszaniu kątowemu wokół osi $X, Y, Z$ ($I_{zz} = \int (x^2 + y^2)\,dm$). Im dalej masa leży od osi obrotu, tym bezwładność rośnie **z kwadratem odległości** ($r^2$)!
- **Wyrazy pozadiagonalne / momenty dewiacji ($I_{xy}, I_{xz}, I_{yz}$)**: informują o **asymetrii rozkładu masy**. Jeśli są niezerowe, obracający się szybko człon generuje dynamiczne momenty gnące na łożyskach (tak jak niewyważone koło w samochodzie!). W `robot.mjcf` przekazujemy wszystkie 6 niezależnych składowych w atrybucie `fullinertia="Ixx Iyy Izz Ixy Ixz Iyz"`.

### Twierdzenie Steinera (Parallel Axis Theorem) w `mjcf_compiler.py`
Jeden człon kinematyczny (np. `pan_yoke`) składa się z kilku części CAD (aluminiowe jarzmo `pan_yoke` + zamocowany w jego ramieniu stojan i wirnik silnika `motor_tilt`). Każda część ma swój własny środek masy $\mathbf{c}_i$ oraz własny tensor $\mathbf{I}_{\text{CoM},i}$. Jak połączyć je w jeden człon w układzie złącza `JNT_pan_z`?

Otwórz funkcję [`_aggregate_link_inertia`](file:///Users/michalklos/Projects/ai/physical-factory/factory/sim/mjcf_compiler.py#L46-L81) w `factory/sim/mjcf_compiler.py` — realizuje ona dokładnie wektorową postać **Twierdzenia Steinera**:

1. Całkowita masa i wspólny środek masy członu:

$$
M = \sum_i m_i, \qquad \mathbf{c}_{\text{total}} = \frac{1}{M} \sum_i m_i \mathbf{c}_i
$$

2. Przesunięcie każdego tensora cząstkowego z jego własnego $\mathbf{c}_i$ do wspólnego $\mathbf{c}_{\text{total}}$ o wektor $\mathbf{r}_i = \mathbf{c}_i - \mathbf{c}_{\text{total}}$:

$$
\mathbf{I}_{\text{total}} = \sum_i \Big( \mathbf{I}_{\text{CoM},i} + m_i \left( (\mathbf{r}_i^T \mathbf{r}_i)\mathbf{I}_3 - \mathbf{r}_i \mathbf{r}_i^T \right) \Big)
$$

W kodzie Pythona (`mjcf_compiler.py`, linie 75–79):
```python
r = c - com_total
r_sq = float(np.dot(r, r))
i_shift = m * (r_sq * np.eye(3) - np.outer(r, r))
i_total += i_com + i_shift
```
Zauważ też, jak kompilator automatycznie dolicza do ostatniego członu (`payload_link`) masę i bezwładność prostopadłościennego ładunku (`nominal_mass_kg = 0.50 kg`, $\frac{1}{12}m(b^2+c^2)$) przesuniętą o `com_offset_mm: [0, 0, 45.0]`!

---

## 4. Dynamika Odwrotna (`mj_inverse`) i Dobór Silników (Stage 3)

Skąd wiemy, czy wybrany silnik BLDC z przekładnią 5:1 uciągnie nasz gimbal bez przegrzania?
W pliku [`factory/sim/dynamics_and_fea.py`](file:///Users/michalklos/Projects/ai/physical-factory/factory/sim/dynamics_and_fea.py#L105-L185) Stage 3 zadaje płynną trajektorię harmoniczną $q(t), \dot{q}(t), \ddot{q}(t)$ na cyklu pracy `cycle_time_s` i wywołuje w każdym kroku czasowym **`mujoco.mj_inverse(model, data)`**.

`MuJoCo` rozwiązuje pełne równanie dynamiki układów wieloczłonowych Newtona-Eulera:

$$
\boldsymbol{\tau}(t) = \mathbf{M}(\mathbf{q})\ddot{\mathbf{q}} + \mathbf{C}(\mathbf{q}, \dot{\mathbf{q}})\dot{\mathbf{q}} + \mathbf{g}(\mathbf{q}) + \boldsymbol{\tau}_{\text{damping/friction}}(\dot{\mathbf{q}})
$$

gdzie:
- $\mathbf{M}(\mathbf{q})\ddot{\mathbf{q}}$ — siły/momenty bezwładności (zależne od aktualnej konfiguracji — np. bezwładność osi Pan zmienia się, gdy oś Tilt pochyla ładunek do przodu!),
- $\mathbf{C}(\mathbf{q}, \dot{\mathbf{q}})\dot{\mathbf{q}}$ — siły odśrodkowe i Coriolisa przy jednoczesnym ruchu obu osi,
- $\mathbf{g}(\mathbf{q})$ — moment grawitacyjny.

Z przebiegu $\tau(t)$ fabryka wylicza **dwie fundamentalnie różne metryki**, których nigdy nie wolno mylić:

1. **Moment szczytowy (`peak_effort`)**: $\tau_{\text{peak}} = \max_t |\tau(t)|$. Musi być mniejszy niż chwilowy moment maksymalny napędu ($\tau_{\text{rated,peak}} = 1.53\text{ Nm}$) z zapasem bezpieczeństwa (`<= 70%`). Ogranicza go **nasycenie magnetyczne stojana, limit prądowy mostka MOSFET (`DRV8316`) oraz wytrzymałość zębów przekładni/paska**.
2. **Moment skuteczny (`rms_effort`)**:

$$
\tau_{\text{RMS}} = \sqrt{\frac{1}{T} \int_0^T \tau^2(t)\,dt}
$$

Dlaczego liczymy średnią kwadratową (RMS), a nie zwykłą średnią arytmetyczną? Ponieważ w silniku BLDC moment jest proporcjonalny do prądu ($\tau = K_t I$), a **moc strat cieplnych Joule'a w miedzianych uzwojeniach jest proporcjonalna do kwadratu prądu**: $P_{\text{heat}} = I^2 R \propto \tau^2$! To właśnie $\tau_{\text{RMS}}$ porównujemy z **momentem ciągłym (`joint_continuous_torque_nm = 0.765 Nm`)**, powyżej którego silnik uległby przegrzaniu i rozmagnesowaniu magnesów neodymowych przy pracy ciągłej.

Następnie moc mechaniczna $P_{\text{mech}}(t) = \sum_j |\tau_j(t)\dot{q}_j(t)|$ jest przeliczana przez sprawność przekładni (`0.85`) i sprawność falownika/silnika (`0.75`) plus pobór spoczynkowy logiki (`+4.0 W`) na `peak_vbus_current_a`, który jest eksportowany w `actuator_sizing.json` prosto do **Stage 4 (ECAD)**!

---

## 5. MES / FEA od podszewki: Co znajduje się w pliku `pan_yoke_stall.inp`?

Otwórz plik [`products/pan_tilt_v01/artifacts/fea/pan_yoke_stall.inp`](file:///Users/michalklos/Projects/ai/physical-factory/products/pan_tilt_v01/artifacts/fea/pan_yoke_stall.inp), który jest generowany w [`_solve_step_linear_fea`](file:///Users/michalklos/Projects/ai/physical-factory/factory/sim/dynamics_and_fea.py#L285-L420) i rozwiązywany przez otwartoźródłowy solver **CalculiX (`ccx`)** (używający składni przemysłowego pakietu **Abaqus**).

Przeczytajmy ten plik jak inżynier wytrzymałościowiec, sekcja po sekcji:

### A. Siatka węzłów i elementów (`*NODE`, `*ELEMENT`)
```text
*NODE, NSET=NALL
1, -17.00000, 51.00000, 68.00000
...
*ELEMENT, TYPE=C3D4, ELSET=EALL
1, 145, 89, 201, 12
```
- `Gmsh` wczytał dokładną bryłę B-Rep `pan_yoke.step` i pociął jej wnętrze na czworościany (tetrahedry).
- Każdy węzeł ma 3 translacyjne stopnie swobody: przemieszczenia $(u_x, u_y, u_z)$ w milimetrach.
- `TYPE=C3D4` oznacza *Continuum 3D, 4-node linear tetrahedron* (4 węzły w narożach czworościanu). *(Uwaga: w Module 6 szczegółowo wyjaśniamy, dlaczego `C3D4` w zginaniu jest zbyt sztywny i w analizie produkcyjnej zastępuje się go 10-węzłowym elementem kwadratowym `C3D10`!).*

### B. Model materiałowy (`*MATERIAL`, `*ELASTIC`, `*SOLID SECTION`)
```text
*MATERIAL, NAME=AL6061T6
*ELASTIC
68900.0, 0.330
*SOLID SECTION, ELSET=EALL, MATERIAL=AL6061T6
```
- Definiujemy izotropowy materiał liniowo-sprężysty (Prawo Hooke'a w 3D) dla stopu aluminium **6061-T6**:
  - Moduł Younga $E = 68\,900\text{ MPa} = 68.9\text{ GPa}$ (sztywność materiału).
  - Liczba Poissona $\nu = 0.33$ (stosunek zwężenia poprzecznego do wydłużenia podłużnego).

### C. Warunki brzegowe i obciążenie udarowe Stall Torque (`*BOUNDARY`, `*STATIC`, `*CLOAD`)
```text
*BOUNDARY
NFIXED, 1, 3
*STEP
*STATIC
*CLOAD
<node_id>, 1, <fx_per_node>
<node_id>, 3, <fz_per_node>
```
- `*BOUNDARY` (`NFIXED, 1, 3`): odbiera przemieszczenia w osiach `1` ($X$), `2` ($Y$) i `3` ($Z$) węzłom na dolnej powierzchni montażowej piasty jarzma ($Z \le \min Z + 1.0\text{ mm}$).
- Skąd bierze się siła obciążająca? Zakładamy **najgorszy scenariusz awaryjny (Worst-Case Hard Stall)**: ładunek uderza w przeszkodę, a silnik osi Tilt generuje pełny moment szczytowy `joint_peak_torque_nm = 1.53 Nm` na ramieniu `45 mm`:

$$
F_{\text{stall}} = \frac{\tau_{\text{peak}}}{L} = \frac{1.53\text{ Nm}}{0.045\text{ m}} = 34.0\text{ N}
$$

Siła ta jest rozłożona pod kątem $45^\circ$ ($0.707 \cdot F$ w kierunku $+X$ i $-Z$) na węzły gniazd łożyskowych w górnej części ramion jarzma (`*CLOAD` = *Concentrated nodal load*). Solver rozwiązuje globalny układ równań sztywności $\mathbf{K}\mathbf{u} = \mathbf{F}$ biblioteką `SPOOLES`.

### D. Jak interpretować wyniki: Tensor naprężeń i hipoteza Hubera-Misesa
W każdym punkcie całkowania elementu solver wylicza 6 składowych symetrycznego tensora naprężeń Cauchy'ego: trzy naprężenia normalne ($\sigma_{xx}, \sigma_{yy}, \sigma_{zz}$) i trzy styczne ($\tau_{xy}, \tau_{xz}, \tau_{yz}$). Aby ocenić, czy ciągliwy metal (jak aluminium 6061-T6 czy stal) zacznie się trwale odkształcać plastycznie, sprowadzamy te 6 liczb do jednej skalarnej wartości **naprężenia zredukowanego Hubera-Misesa (von Mises stress)** — zobacz wzór w [`_parse_calculix_dat_max_vm`](file:///Users/michalklos/Projects/ai/physical-factory/factory/sim/dynamics_and_fea.py#L266-L280):

$$
\sigma_{\text{vM}} = \sqrt{\frac{1}{2}\left[(\sigma_{xx}-\sigma_{yy})^2 + (\sigma_{yy}-\sigma_{zz})^2 + (\sigma_{zz}-\sigma_{xx})^2 + 6(\tau_{xy}^2 + \tau_{xz}^2 + \tau_{yz}^2)\right]}
$$

Współczynnik bezpieczeństwa przeciwko uplastycznieniu wynosi:

$$
\text{SF} = \frac{\sigma_y}{\max \sigma_{\text{vM}}}, \qquad (\sigma_{y,\text{Al6061-T6}} = 276\text{ MPa})
$$

> [!NOTE]
> Dla materiałów **kruchych lub anizotropowych** (np. wydruków 3D FDM z PLA/PETG pracujących na rozrywanie międzywarstwowe!) hipoteza von Misesa **nie wystarcza** — tam o pęknięciu decyduje maksymalne naprężenie główne rozciągające ($\sigma_1$) oraz obniżona wytrzymałość w osi druku $Z$!

---

## Pytania kontrolne po Module 2
1. Dlaczego przy zwiększeniu przełożenia przekładni $N$ (np. z `5:1` na `10:1`) moment na wyjściu rośnie $N$-krotnie, ale bezwładność wirnika silnika widziana od strony obciążenia rośnie aż **$N^2$-krotnie** ($100\times$)? Jak wpływa to na dynamikę i uderzenia przy zablokowaniu osi (*jam*)?
2. Sprawdź w `dynamics_and_fea.py`, jakie części są poddawane analizie FEA w `pan_tilt_v01`, a jakie w `cart_pole_v01` (`fea_targets`).
3. Jeśli zmniejszysz `mesh_min` i `mesh_max` dwukrotnie w `_solve_step_linear_fea`, jak zmieni się czas obliczeń (skalowanie 3D), a w którą stronę przesunie się obliczone `max_von_mises_mpa`?
