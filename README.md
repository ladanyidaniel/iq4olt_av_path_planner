# `parkolohaz_planner` – önvezető autó a városban: útkeresés és párhuzamos parkolás ROS 2-ben

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-34aec5)](https://docs.ros.org/en/humble/) ![Python](https://img.shields.io/badge/Python-3.10-blue)

Egy autó egy négyzetrácsos utcahálózatban közlekedik. RViz-ben egy utcai pontra kattintva odamegy, egy szabad parkolóhelyre kattintva pedig **tolatva, párhuzamosan beparkol**. Ha parkol, és új célt kap, előbb kiparkol. Az útvonalat **A\*** tervezi a felfújt foglaltsági rácson. Az autót **pure pursuit** vezeti előre és tolatva, előrelátó sebességprofillal és vészfékkel. A beparkoló ív a tárgy **polinomos lokális tervezőjének** képlete.

**Tárgy:** Autonóm járművek és robotok programozása (GKNB_AUTM078), Széchenyi István Egyetem
**Téma:** Önvezető járművek útkeresése és tervezése ismert algoritmusok segítségével ROS 2-ben
**Készítette:** Ladányi Dániel

![Beparkolás tolatva](img/beparkolas.gif)

## Tartalom

- [Működés](#működés)
- [Telepítés és futtatás](#telepítés-és-futtatás)
- [Architektúra](#architektúra)
- [Algoritmusok](#algoritmusok)
- [Modulok](#modulok)
- [Paraméterek](#paraméterek)
- [Mérési eredmények](#mérési-eredmények)
- [Tesztek](#tesztek)
- [Fejlesztés menete](#fejlesztés-menete)
- [Felhasznált források](#felhasznált-források)

## Működés

![A 3D város RViz-ben](img/varos_3d.png)

1. Indításkor a város betöltődik egy szövegfájlból (`maps/varos.txt`): 4 háztömb, 12 m széles utcák, az utcák mentén párhuzamos parkolósávok, 8 szabad hellyel (fehér keret, „P”).
2. **Kattintás egy utcai pontra (2D Goal Pose):** az A* utat tervez, a vezérlő végigvezeti rajta az autót.
3. **Kattintás egy szabad parkolóhelyre:** az autó elhalad a hely mellett, megáll, majd tolatva, harmadfokú polinom mentén beáll a helyre.
4. **Új cél parkoló helyzetből:** az autó kicsit hátrébb áll, polinomon kikanyarodik a sávba, majd megy tovább.
5. **Ha előre ütközne** (pl. meg kell fordulnia egy utcában): megáll, tolatva fordul egyet, és újra próbálja.

| Szín | Jelentés |
| --- | --- |
| Kék autó | előre halad |
| Narancs autó | tolat |
| Piros autó | ütközés (a szimulátor jelzi, a mérésekhez) |
| Zöld vonal | tervezett út |
| Sárga gömb | pure pursuit előretekintési pont |
| Piros vonal | előrelátás: a vezérlő által fejben végigvezetett következő méterek |

## Telepítés és futtatás

```bash
cd ~/ros2_ws/src
git clone https://github.com/ladanyidaniel/iq4olt_av_path_planner
cd ~/ros2_ws
colcon build --packages-select parkolohaz_planner --symlink-install
source install/setup.bash
ros2 launch parkolohaz_planner parkolohaz.launch.py
```

A launch fájl mindent elindít: `map_publisher`, `world_viz`, `planner`, `vehicle_sim`, `pure_pursuit` és az RViz a mentett 3D nézettel.

- **2D Goal Pose:** cél kijelölése (utca vagy parkolóhely).
- **2D Pose Estimate:** az autó áthelyezése.

> Ha a `maps`, `launch`, `config` vagy `rviz` mappában fájlt törölsz vagy átnevezel, a szimlinkes build elakadhat. Ilyenkor: `rm -rf build/parkolohaz_planner install/parkolohaz_planner`, majd újra build.

## Architektúra

```mermaid
flowchart LR
  MAP[(maps/varos.txt)] --> M[map_publisher]
  MAP --> W[world_viz]
  MAP --> P[planner]
  M -->|/map| P
  M -->|/map| S[vehicle_sim]
  M -->|/map| PP[pure_pursuit]
  R[RViz] -->|/goal_pose| P
  R -->|/initialpose| S
  P -->|/plan| PP
  PP -->|/cmd_vel| S
  S -->|TF map → base_link| P
  S -->|TF map → base_link| PP
  W -->|/world_markers| R
  S -->|/vehicle_markers| R
  PP -->|/lookahead_marker, /prediction| R
  P -->|/cost_map| R
```

| Node | Feliratkozik | Publikál |
| --- | --- | --- |
| `map_publisher` | – | `/map` (`nav_msgs/OccupancyGrid`, transient local) |
| `world_viz` | – | `/world_markers` (`MarkerArray`: épületek, parkoló autók, helyek) |
| `planner` | `/map`, `/goal_pose`, TF | `/plan` (`nav_msgs/Path`), `/cost_map` |
| `pure_pursuit` | `/plan`, `/map`, TF | `/cmd_vel` (`Twist`), `/lookahead_marker`, `/prediction` |
| `vehicle_sim` | `/cmd_vel`, `/initialpose`, `/map` | TF `map → base_link`, `/vehicle_markers` |

**Előre és tolatás egy `Path` üzenetben:** a `/plan` minden pózának orientációja az autó iránya. Ahol ez a haladási iránnyal szemben áll, ott az autó tolat. Így a szabványos `nav_msgs/Path` elég, nem kell saját üzenettípus.

## Algoritmusok

### 1. Térkép, felfújás, költség

![Költségtérkép és tervezett út](img/koltsegterkep.png)

- A szövegtérképen egy karakter 1 m × 1 m: `#` épület vagy fal, `P` parkoló autó, `_` szabad parkolóhely, `.` út. Egy karaktert 4 × 4 cellára bontunk (0,25 m-es felbontás, 336 × 336 cella).
- **Felfújás:** az A* egy pontot tervez, az autó viszont 1,8 m széles. Az akadályoktól 1,2 m-en belül (fél autószélesség + ráhagyás) a cella tiltott. A távolságot egyetlen szélességi bejárás (BFS) számolja az összes akadálycellából egyszerre.
- **Falközeli költség:** 1,2 és 5 m között a cella drágább, minél közelebb van a falhoz. Így az út nem súrolja a parkoló autókat.

### 2. A\* útkeresés

- 8 szomszédos rács, lépésköltség 1 vagy √2, plusz a cella költsége. Átlósan nem lehet sarkot vágni.
- Heurisztika: **octile távolság**, `h = (dx + dy) + (√2 − 2) · min(dx, dy)`. Akadálymentes 8 irányú mozgásnál ez pontos, tehát admisszibilis, ezért az A* optimális utat ad.
- Prioritási sor (`heapq`), `came_from` visszakövetés.

### 3. Rálátás-alapú egyenesítés és simítás

A költség miatt az A* útja ott is hullámzik, ahol az utca egyenes (pl. ha az egyik oldalon autók parkolnak, a másikon nem). Ezért:

1. **Rálátás:** ha egy későbbi útpont egyenes vonalon elérhető úgy, hogy közben végig elég messze maradunk az akadályoktól (költség ≤ `shortcut_cost`), a közbülső pontokat kihagyjuk.
2. **Újramintavételezés** 0,5 m-enként.
3. **Gradiens-simítás:** a pontokat a szomszédaik átlaga felé húzzuk, de egyik sem kerülhet tiltott cellába. Ez lekerekíti a sarkokat.

### 4. Pure pursuit előre és tolatva

A tárgy Szabályozás fejezetének képletei (kinematikai bicikli modell, hátsótengely-referencia):

$$\kappa = \frac{2x}{l^2}, \qquad \delta = \arctan(L\,\kappa)$$

ahol `l` az előretekintési pont távolsága, `x` az oldalirányú eltérése a jármű koordináta-rendszerében, `L = 2,7 m` a tengelytáv.

- **Adaptív előretekintés:** `l = clamp(k · v, l_min, l_max)`, vagyis előretekintési idő (1 s, 1,5–5 m).
- **Tolatás:** a vezérlő „hátrafelé néz” (ψ + π), és a kormányszög előjele megfordul: `δ = arctan(−L κ)`.

### 5. Előrelátó sebességprofil

Az út minden pontjára előre kiszámoljuk a sebességet:

1. kanyarban: `v ≤ sqrt(a_lat / |κ|)`, a görbületet három szomszédos pontra illesztett körből számoljuk;
2. **visszafelé haladva:** a kanyar *előtt* már fékezni kell, `v_i ≤ sqrt(v_{i+1}² + 2·a_fék·Δs)`;
3. előrefelé haladva: gyorsítás legfeljebb `a_gyorsítás`-sal, a cél előtt 0-ra.

### 6. Vészfék és megfordulás

A vezérlő minden lépésben **fejben végigvezeti** az autót a fékútnál 1 m-rel hosszabb szakaszon, ugyanazzal a pure pursuittal (piros vonal RViz-ben). Ha a képzeletbeli menet közben az autó körvonala falba érne, előre haladáskor megáll, és tolatva fordul egyet a kívánt iránnyal ellentétes kormánnyal (háromlépéses fordulás). Ez legfeljebb 8-szor ismétlődhet.

### 7. Párhuzamos parkolás

A beparkoló ív a tárgy polinomos lokális tervezőjének (`arj_local_planner`) képlete:

$$y(x) = a_2 x^2 + a_3 x^3,\qquad a_3 = \frac{Y_s - \frac{dY_s}{2} s}{-0.5\, s^3},\qquad a_2 = \frac{dY_s - 3 a_3 s^2}{2 s}$$

ahol `(s, Y_s)` a cél a kiindulási jármű-koordinátarendszerben, `dY_s = tan(θ_cél) = 0`.

![Tolatás a helyre](img/tolatas.png)

**Miért tolatva?** Kiszámoltuk és szimulációban is ellenőriztük: ha az autó előre megy be a járda mellé, a kormányzott eleje kilendül, és az első belső sarka **bármilyen sima ív mentén** belemegy a járdába. A számolás szerint ehhez több mint 30 m hosszú parkolóhely kellene. Tolatáskor viszont a hátsó tengely a forgáspont, a vezető pont a mindössze 0,9 m-es hátsó túlnyúlás, így a sarok csak kb. 7 cm-t lendül ki. Ezért parkol mindenki tolatva.

**A manőver:**
1. A* a hely mellé, a sávba (3 m-rel kintebb a helynél, kb. 10 m-rel előrébb);
2. egyenes, 6 m-es ráállás a sávban;
3. megállás és irányváltás;
4. tolatás a polinomon (s = 10 m, Y_s = 3 m, legkisebb ívsugár ≈ 5,6 m > a jármű 3,9 m-es fordulókörsugara);
5. 1 m egyenes tolatás, hogy az autó kiegyenesedjen.

Mindkét irányból mind a 8 helyre a teljes autókörvonal előre le van ellenőrizve. **Kiparkolás:** 1,5 m tolatás, majd a polinom előre, ki a sávba.

## Modulok

| Fájl | Feladat | Fő elemek |
| --- | --- | --- |
| `grid_utils.py` | szövegtérkép → rács, méter ↔ cella, BFS távolságtérkép, felfújt költségtérkép | `load_ascii_map`, `build_cost_grid` |
| `astar.py` | A* 8-szomszédos rácson | `astar`, `octile` |
| `path_tools.py` | ritkítás, újramintavételezés, rálátás-rövidítés, simítás, görbület, sebességprofil | `shortcut`, `smooth`, `speed_profile` |
| `pure_pursuit.py` | pure pursuit geometria | `find_lookahead_point`, `curvature_to_point`, `steering_from_curvature` |
| `footprint.py` | az autó körvonala és ütközésvizsgálata | `collides`, `predict_collision` |
| `controller.py` | a „vezető”: követés előre és tolatva, előrelátás, vészfék, állapotgép (DRIVE, SWITCH, MANEUVER, DONE, STUCK) | `Controller` |
| `parking.py` | szabad helyek felismerése, polinomos be- és kiparkolás | `find_spots`, `polynomial`, `park_in`, `park_out` |
| `route.py` | teljes út összeállítása: kiparkolás + A* + beparkolás, szakaszok ↔ pózok | `Planner`, `segments_to_poses` |
| `yaw_utils.py` | yaw ↔ kvaternió | |
| `map_publisher.py` | node: `/map` | |
| `planner_node.py` | node: célra tervez, `/plan` | |
| `pure_pursuit_node.py` | node: `/cmd_vel`, markerek | |
| `vehicle_sim.py` | node: kinematikai bicikli modell, gyorsuláskorlát, TF, 3D autó, az első kerekek a kormányszöggel fordulnak | |
| `world_viz.py` | node: 3D város a térképfájlból | |

Az algoritmusok ROS-tól független modulokban vannak. A node-ok csak a ROS-os „burkot” adják, így a logika ROS nélkül tesztelhető.

## Paraméterek

Minden a `config/params.yaml`-ban van. A legfontosabbak:

| Node | Paraméter | Alapérték | Hatás |
| --- | --- | --- | --- |
| planner | `inflation_radius` | 1,2 m | ezen belül tilos a cella |
| planner | `cost_radius`, `cost_weight` | 5 m, 5 | mennyire kerülje a falakat |
| planner | `shortcut_cost` | 2,5 | kisebb: óvatosabb; nagyobb: egyenesebb út |
| pure_pursuit | `lookahead_min`, `lookahead_max`, `lookahead_gain` | 1,5 m, 5 m, 1 s | előretekintés (min = max: fix) |
| pure_pursuit | `v_max`, `v_reverse` | 3 m/s, 1 m/s | sebesség előre és tolatva |
| pure_pursuit | `a_lat_max`, `a_brake` | 1,5 m/s², 1,5 m/s² | kanyar- és fékezési korlát a profilhoz |
| pure_pursuit | `safety_margin` | 1 m | ennyivel néz előre a fékúton túl |
| vehicle_sim | `wheelbase`, `max_steer_deg` | 2,7 m, 35° | a jármű geometriája |

A `pure_pursuit` paraméterei futás közben is állíthatók: `ros2 param set /pure_pursuit lookahead_gain 1.5`.

## Mérési eredmények

![Megtett út](img/megtett_ut.png)

**Feladatsor** (start → parkolóhely → kereszteződés → parkolóhely → parkolóhely → sarok → parkolóhely), 6 egymást követő cél: **mind teljesült, 0 ütközés**.

| Mérés | Eredmény |
| --- | --- |
| Beparkolás pontossága (hossz / oldal / szög) | ±0,3 m / 5 cm / 1,4° |
| Eltérés az úttól beparkoláskor (átl. / max) | 0,13 / 0,34 m |
| Tervezési idő | 40–300 ms |

**Lookahead hangolás** (start → jobb felső sarok, 2 kanyar):

| Lookahead | Idő | Átl. / max eltérés | Ütközés |
| --- | --- | --- | --- |
| fix 1 m | 51,7 s | 0,17 / 1,39 m | 0 |
| fix 2 m | 51,2 s | 0,15 / 0,86 m | 0 |
| fix 3 m | 50,9 s | 0,14 / 0,57 m | 0 |
| fix 5 m | 50,5 s | 0,17 / 1,16 m | 0 |
| fix 8 m | 50,0 s | 0,24 / 1,96 m | 0 |
| **adaptív 1,5–5 m, 1 s** | **51,0 s** | **0,14 / 0,52 m** | **0** |

Kis lookaheadnél hirtelenebb a kormányzás, és nagyobb a túllövés a kanyar után, nagynál pedig az autó levágja a kanyart. Az adaptív változat egyenesben messze, kanyarban közel néz, ezért a legpontosabb.

**Útvonal-egyenesítés** (ugyanaz az út):

| `shortcut_cost` | Összes kanyarodás | Idő | Átl. / max eltérés |
| --- | --- | --- | --- |
| nincs egyenesítés | 334° | 52,5 s | 0,15 / 0,52 m |
| 1,0 | 89° | 50,8 s | 0,13 / 0,28 m |
| 2,5 | 89° | 51,0 s | 0,14 / 0,52 m |
| 4,0 | 86° | 50,7 s | 0,15 / 0,63 m |

Az úton egyetlen 90°-os kanyar van, vagyis az egyenesítés után az autó gyakorlatilag a minimális kanyarodással megy végig, a felesleges S-ek eltűnnek.

Videó: *(link)*

## Tesztek

```bash
cd ~/ros2_ws/src/iq4olt_av_path_planner
python3 -m pytest test/test_algorithms.py -v
```

| Teszt | Mit ellenőriz |
| --- | --- |
| `test_straight_line`, `test_goes_around_wall`, `test_no_path` | A*: egyenes út, kerülő, nincs út |
| `test_pure_pursuit_turns_toward_point`, `test_curvature_formula` | pure pursuit: kormányzási irány, κ = 2x/l² |
| `test_speed_profile_brakes_before_curve` | a sebességprofil már a kanyar előtt lassít |
| `test_controller_stops_before_wall` | vészfék fal előtt |
| `test_parallel_parking_polynomial` | a polinom a célba ér, a cél iránya 0 |

## Fejlesztés menete

A projekt egy parkolóház-labirintusból indult: A* a felfújt rácson, pure pursuit követés.

![Első változat: parkolóház](img/regi_parkolohaz.png)
![Első változat: költségtérkép és A* út](img/regi_utvonal.png)

Ezt követte, a commitok sorrendjében:
1. sima út és előrelátó sebességprofil;
2. vészfék és tolatásos megfordulás;
3. várostérkép párhuzamos parkolóhelyekkel;
4. tolatásos parkolás a tárgy polinomjával;
5. rálátás-alapú egyenesítés;
6. 3D megjelenítés.

## Felhasznált források

- Csomag-sablon: [sze-info/ros2_py_template](https://github.com/sze-info/ros2_py_template)
- Node-szerkezet és TF broadcast mintája: [sze-info/arj_packages](https://github.com/sze-info/arj_packages) (`arj_intro_py`, `arj_transforms_py`)
- Polinomos lokális tervező (a parkolási ív képlete): [sze-info/arj_packages – arj_local_planner](https://github.com/sze-info/arj_packages)
- Tananyag: [Tervezés](https://sze-info.github.io/ajr/tervezes/), [Szabályozás](https://sze-info.github.io/ajr/szabalyozas/), [QoS](https://sze-info.github.io/ajr/ros2halado/qos/), [ROS 2 marker és launch](https://sze-info.github.io/ajr/onallo/ros2launchmarker/)
- R. C. Coulter: *Implementation of the Pure Pursuit Path Tracking Algorithm*, CMU-RI-TR-92-01, 1992
- A* algoritmus: [hu.wikipedia.org/wiki/A*_algoritmus](https://hu.wikipedia.org/wiki/A*_algoritmus)

## Licensz

GNU General Public License v3.0 (a sablonból átvéve)
