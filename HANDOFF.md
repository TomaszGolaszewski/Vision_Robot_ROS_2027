# HANDOFF (stan na 2026-12-30)

Zasady projektu, architektura i pułapki są w `CLAUDE.md`. Tu jest tylko bieżący stan prac.

## Cel
FANUC CRX-10iA/L z kamerą na flanszy wykrywa marker ArUco trzymany przez operatora i podąża za nim. Najbliższy cel:
pierwsze powolne śledzenie markera na prawdziwym robocie (`mode:=direct`).

## Zrobione
- **Sieć:** profil NetworkManager `fanuc-robot` (`enp4s0`, 192.168.11.50/24, autoconnect, never-default); internet przez Wi-Fi.
- **Hand-eye:** narzędzie `calibrate_hand_eye`; wynik jest domyślną wartością `camera_mount` w `launch/detect_marker.launch.py`.
- **Strefa robocza:** narzędzie `measure_workspace`; x 0.472..0.908, y -0.740..-0.024, z 0.311..0.905 m (zapas 0,1 m wliczony),
  w `config/params.yaml` i `robot_controller.py`. Twarde limity: stół (z_min), korpus robota (x_min).
- **Prawdziwy robot, 2026-12-30:** sam sterownik 30 s i sterownik + Servo bez celu 30 s: robot stał, TF zgodny z kontrolerem do 0,02 mm.
- **Ruch 3 cm w górę i z powrotem:** pierwsza próba przerwana limitem czasu (5 mm, 0,6 mm/s). Po poprawce udany: 29,98 mm,
  18 mm/s, odchyłka w bok 0,05 mm, bez alarmów.
- **Poprawka (NIE w commicie, ostatni commit to 0.1.12):** Servo wysyła `JointTrajectory` do `joint_trajectory_controller`.
  Pliki: `launch/robot.launch.py`, `config/servo.yaml`, `mock_home.py`, `package.xml`, README, CLAUDE.md, CHANGELOG `[Unreleased]`.

## Zostało
1. Dostroić na mocku zostawanie robota za celem (następny krok, niżej).
2. Pierwsze śledzenie `direct` na robocie, marker poruszany powoli. Wymaga osobnej zgody użytkownika.
3. Tryb `circle`: 5 cm w 10 s to 0,031 m/s, ponad limit 0,03, więc okrąg wychodzi za mały; wydłużyć `period_s` (np. 20 s).
4. Strojenie Kalmana na rosbagach (szumy dobrane tylko na danych syntetycznych).
5. Z docelowym narzędziem i kamerą powtórzyć `calibrate_camera`, `calibrate_hand_eye` i `measure_workspace`.

## Decyzje i powody
- **Błąd hand-eye ok. 5 mm zaakceptowany** przez użytkownika na tym etapie. Mocowanie kamery może mieć minimalny luz. Znaczniki
  zera J4 się pokrywają, masteringu nie zmieniano.
- **Uprawnienia czasu rzeczywistego pominięte na razie** (decyzja użytkownika). Przy szarpaniu wrócić do tego najpierw.
- **`JointTrajectory` zamiast `Float64MultiArray`:** w tym drugim trybie Servo liczy krok od zmierzonych, opóźnionych przegubów.
- **Pozycja przy kalibracjach z HTTP `MD/CURPOS.DG` + URDF:** tylko odczyt, bez sterownika, niezależnie od UTOOL/UFRAME.
- **AUTO zamiast T1:** sterownik FANUC wymaga AUTO i wyłączonego pendanta.
- **Zgody użytkownika dotyczyły pojedynczych kroków** (sterownik, Servo, ruch 3 cm); żadna nie obejmuje śledzenia.

## Ważne pliki
- `src/robot_machining_controller/launch/`: `robot.launch.py` (sterownik + Servo), `detect_marker.launch.py`, `follow_marker.launch.py`
- `src/robot_machining_controller/config/`: `params.yaml`, `servo.yaml`, `camera_calibration_201016.yaml`
- `src/robot_machining_controller/robot_machining_controller/`: `robot_controller.py` (bramka bezpieczeństwa), `pose_math.py`
- `docs/calibration_procedure.md`: procedury i zapis pomiaru strefy
- Poza repo: `~/hand_eye_views`, `~/hand_eye_views_2` (dane hand-eye), `~/vision_robot_tests` (skrypty testowe, `move_data_r2real.npz` = udany ruch)

## Znane błędy i ograniczenia
- `robot_controller` prowadzi cel do 30 mm/s, robot osiąga ok. 20 mm/s (wygładzanie Servo): przy ruchu 15 cm zostaje do 65 mm w tyle.
- Od końca trajektorii Servo do ruchu robota mija ok. 0,19 s, z czego 0,1 s to `max_expected_latency` w `servo.yaml`.
- Raz na mocku Servo zamilkło na 0,24 s w środku ruchu; nie powtórzyło się w 5 próbach, przyczyna nieznana.
- Prędkość na robocie lekko faluje (J6 chwilowo 2,45 zamiast 1,9 deg/s); możliwa przyczyna to brak RT, niepotwierdzone.
- Ogniskowa kamery w pliku jest prawdopodobnie ok. 4-5 % za duża.
- Na mocku `fanuc_gpio_controller` nie startuje (błąd w logu jest normalny), stąd `mock_robot:=true`.
- Działający sterownik zeruje RO1-2 (chwytak), DO101-112, F1-32, R3-R5.
- 2026-12-29 był alarm SYST-325 (błąd ładunku); masa narzędzia (schemat 1: 1,31 kg) nie została potwierdzona.

## Komendy
```bash
source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
colcon build --packages-select robot_machining_controller && source install/setup.bash
(cd src/robot_machining_controller && python3 -m pytest test -q)      # oczekiwane: 37 passed, 2 xfailed
# ruch w górę i z powrotem na mocku, z opóźnieniem przegubów jak na robocie (z katalogu repo):
ROS_DOMAIN_ID=90 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST DELAY=0.04 UP=0.15 TAG=_a python3 ~/vision_robot_tests/move_test.py mock
```
`move_test.py`: `UP` = wysokość [m], `DELAY` = opóźnienie [s], `TAG` = przyrostek logów. Równoległe próby: różne `ROS_DOMAIN_ID` i `TAG`.
**`move_test.py real` rusza prawdziwym robotem.** Startuje tylko z pozy `HOME` wpisanej w skrypcie (tam robot stał po ostatnim ruchu).

## Następny krok
Użytkownik dostał propozycję strojenia i jeszcze na nią nie odpowiedział. Na mocku z `DELAY=0.04` zmniejszyć zostawanie za
celem bez podnoszenia limitów prędkości, np. `max_linear_speed` w `params.yaml` poniżej osiąganych ok. 20 mm/s (analogicznie
kątowa) i krótsze `max_expected_latency`. Potem cały łańcuch `direct` na mocku i dopiero wtedy pytanie o zgodę na robota.
