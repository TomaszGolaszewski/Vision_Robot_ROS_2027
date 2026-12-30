# HANDOFF (stan na 2026-12-30, ok. 14:30)

Zasady projektu, architektura, parametry i pułapki są w `CLAUDE.md` (przeczytaj najpierw). Tu jest tylko bieżący stan prac.
Uwaga: zegar kontrolera robota spieszy się o ok. 48 min względem komputera (próba z 14:24 ma w alarmach 15:11).

## Cel
FANUC CRX-10iA/L z kamerą na flanszy wykrywa marker ArUco trzymany przez operatora i podąża za nim (`mode:=direct`: kamera na wprost
markera, 440 mm od niego). Teraz: spokojne śledzenie na prawdziwym robocie do 30 mm/s. Docelowo marker porusza się 200 mm/s.

## Stan w skrócie
Robot śledził marker przez pełne 30 s, ale pływał o ok. 2 cm i 3 razy stanął na ok. 4,5 s przez wykrytą siłę kontaktu (SYST-320).
Poprawki tego problemu jeszcze nie ma. Ostatni commit to 0.1.14; późniejsze zmiany **nie są w commicie**: marker 50 mm, bufor DDS,
filtr kąta, opisy.

## Zrobione
- **Sieć i kalibracje:** profil NetworkManager `fanuc-robot` (`enp4s0`, 192.168.11.50/24), hand-eye (`camera_mount` w `detect_marker.launch.py`),
  strefa robocza x 0.472..0.908, y -0.740..-0.024, z 0.311..0.905 m (`params.yaml`; twarde granice to stół i korpus robota).
- **0.1.13:** Servo wysyła `JointTrajectory` (wcześniej robot prawie nie jechał: 0,6 mm/s).
- **0.1.14:** `scale` w `servo.yaml` = 1,75 x limity `robot_controller`, bo filtr Servo obcinał prędkość do 57 %. Pilnuje tego `test_config.py`.
- **Bufor DDS (bez commita):** `config/fastdds.xml`, ustawiany w `detect_marker.launch.py`. Bez niego ginęła połowa klatek, z przerwami do 4 s;
  z nim 25,3 klatki/s i przerwa najwyżej 0,04 s (prawdziwa kamera i sterownik).
- **Filtr kąta (bez commita):** `kalman_rot_noise` 0,001 -> 1e-5. Mock z nagranym ruchem ręki: droga robota 540 -> 387 mm.

Próby na prawdziwym robocie, wszystkie do 30 mm/s:

| Próba | Wynik | Dane w `~/vision_robot_tests` |
|---|---|---|
| Ruch 3 cm góra-dół po 0.1.14 | udany: 30,4 mm/s, w bok 0,06 mm, opóźnienie ok. 0,22 s | `move_data_r3real.npz` |
| Detekcja bez ruchu, marker 50 mm nieruchomy | szum 0,12 mm i ok. 0,3 deg (kamera patrzyła ok. 9 deg z boku) | `detect_only.npz` |
| Śledzenie 1, tablica ruszona ręką | przerwane po ok. 2 s ruchu progiem skryptu 3 deg (za ciasny, teraz 5) | `follow_r1_real.npz` |
| Śledzenie 2 | przerwane przed ruchem: chwilowy zanik danych (niżej), skrypt poprawiony | `follow_r2_real.npz` |
| Śledzenie 3, tablica zamocowana, 30 s | dojazd 95 mm / 15 deg w ok. 4 s, potem pływanie i 3 x SYST-320 | `follow_r3_real.npz` |

Na mocku łańcuch `direct` przechodzi scenariusze: ruch 20 mm/s, przechylanie, drżenie, znikający marker, wyjście poza strefę.

## Główny problem: zatrzymania SYST-320 i pływanie
- **Fakty:** przy nieruchomej tablicy zmierzony kąt markera 50 mm szumi 2-4,5 deg, gdy kamera patrzy na wprost, a tylko 0,4 deg pod kątem 15 deg.
  1 deg kąta przesuwa cel o ok. 8 mm. Przed zatrzymaniami przeguby zmieniały kierunek w ok. 0,1 s. Kontroler zapisał SYST-320
  (siła kontaktu), po ok. 4,5 s SYST-319 (samoczynne wznowienie). Sterownik podawał wtedy `motion_possible=False` i `robot_controller`
  poprawnie przestawał wysyłać komendy.
- **Prawdopodobna przyczyna (niepotwierdzona):** skaczący cel i brak ograniczenia nagłej zmiany kierunku w `robot_controller`
  (`shortcut` w `timer_callback`: rampa dotyczy tylko wartości prędkości). Użytkownik nie odpowiedział jeszcze, czy ktoś dotknął robota
  lub zahaczył kabel.
- **Mock tego nie pokaże:** nie wykrywa kontaktu, a syntetyczny marker 50 mm na wprost szumi mniej (0,2-0,7 deg). Sukces na mocku nie jest
  dowodem, że problem zniknął na robocie.

## Zostało
1. Rampa wektora prędkości w `robot_controller` i powrót do markera 100 mm (następny krok, niżej).
2. Śledzenie na robocie: najpierw tablica zamocowana, potem w ręku. Każda próba za osobną zgodą.
3. `follow_test.py` nie zgłasza chwilowego `motion_possible=False`; powinien wypisać takie zatrzymania w wyniku.
4. Zanik danych po starcie TF kamery przy `follow_marker.launch.py` (niżej, znane błędy).
5. Strojenie Kalmana na dalszych nagraniach. Szumy położenia nadal dobrane na danych syntetycznych.
6. Droga do 200 mm/s: limit powyżej 200 mm/s, większe `max_linear_accel` (przy 0,2 m/s2 rozpędzanie trwa 1 s), krótsze `max_expected_latency`
   (0,05 s: opóźnienie 70 zamiast 120 ms na mocku), predykcja z prędkości Kalmana, ocena bezpieczeństwa pracy z operatorem.
   Pionowy ruch 200 mm/s na mocku działa.
7. Tryb `circle`: 5 cm w 10 s to 0,031 m/s, ponad limit 0,03, więc okrąg wychodzi za mały; wydłużyć `period_s` (np. 20 s).
8. Z docelowym narzędziem i kamerą powtórzyć `calibrate_camera`, `calibrate_hand_eye` i `measure_workspace`.

## Decyzje i powody
- **Każdy ruch prawdziwego robota wymaga osobnej zgody użytkownika.** Dotychczasowe zgody dotyczyły pojedynczych prób i są wykorzystane.
- **Limity 0,03 m/s i 0,15 rad/s zostają** na czas prób; zwiększać stopniowo. Limitu siły kontaktu nie podnosić: chroni człowieka przy robocie.
- **Skala Servo x 1,75 zamiast wyłączenia filtra lub niższego limitu:** filtr obcina prędkość proporcjonalnie, więc niższy limit nic by nie dał.
- **Marker 50 mm to zmiana tymczasowa** na prośbę użytkownika. Zalecany powrót do 100 mm (błąd kąta poniżej 0,5 deg także na wprost według
  wcześniejszych testów); użytkownik jeszcze o tym nie zdecydował.
- **`kalman_rot_noise` 1e-5:** operator trzyma tablicę w ręku, a kąt waha się wtedy o ok. 6 deg w 1 s. Koszt: reakcja na przechył ok. 0,6 s później.
- **Próg 5 deg w `follow_test.py`** (komenda przed przegubem), za zgodą użytkownika: przy opóźnieniu 0,2-0,3 s próg 3 deg przerywał normalny ruch.
- **`JointTrajectory` zamiast `Float64MultiArray`:** w tym drugim trybie Servo liczy krok od opóźnionych przegubów.
- **AUTO zamiast T1:** sterownik FANUC wymaga AUTO i wyłączonego pendanta.
- **Błąd hand-eye ok. 5 mm zaakceptowany** przez użytkownika na tym etapie; możliwy minimalny luz mocowania kamery.
- **Uprawnienia czasu rzeczywistego pominięte na razie** (decyzja użytkownika). Jeśli szarpanie zostanie po poprawkach, wrócić do tego.

## Ważne pliki
W `src/robot_machining_controller/`:
- `robot_machining_controller/robot_controller.py`: bramka bezpieczeństwa, limity i rampa prędkości; `pose_math.py`: cała matematyka
  (`ramp_speed`, `limit_step`, `PoseKalman`); `workpiece_position_detector.py`, `trajectory_generator.py`
- `launch/`: `robot.launch.py` (sterownik + Servo), `detect_marker.launch.py` (kamera + detektor), `follow_marker.launch.py` (cały łańcuch)
- `config/`: `params.yaml`, `servo.yaml`, `fastdds.xml`, `camera_calibration_201016.yaml`; `test/`: testy

Poza repo, w `~/vision_robot_tests` (bez kontroli wersji):
- `follow_test.py`: śledzenie z nadzorem, mock lub robot; `move_test.py`: ruch góra-dół, mock lub robot
- `detect_only.py`: kamera i sterownik prawdziwego robota, bez Servo i bez ruchu; `record_marker.py`: sama kamera
- `chain.py`, `chain_report.py`: symulowana kamera i raport; `delayed_servo.launch.py`: mock z opóźnieniem przegubów
- `marker_hand1.npz`: nagrany ruch ręki (scenariusz `hand`)

Dane hand-eye: `~/hand_eye_views`, `~/hand_eye_views_2`. Procedury kalibracji: `docs/calibration_procedure.md`.

## Znane błędy i ograniczenia
- **Rozmiar markera musi zgadzać się z wydrukiem.** Teraz 50 mm; przy markerze 100 mm odległość wyszłaby dwa razy za mała.
- **Zanik danych:** do ok. 3 s po starcie `static_transform_publisher` (TF kamery) odbiorcy przez ok. 0,33 s nie dostają żadnych tematów (mock i robot).
  Nadawca nie milknie, mechanizm nieznany, nie zależy od QoS ani `fastdds.xml`. `follow_test.py` to przeczekuje. W `follow_marker.launch.py` wszystko
  startuje naraz, więc zanik może tam na chwilę zatrzymać robota (`status_timeout_s` 0,2 s).
- Prędkość chwilowa na robocie do 37 mm/s przy limicie 30 (punkt zadany nie przekraczał 30); przyczyna nieznana, wyjaśnić przed zwiększaniem prędkości.
- Opóźnienie robota ok. 0,2 s, z czego 0,1 s to `max_expected_latency` w `servo.yaml`; mock z `DELAY=0.04` ma 0,12 s.
- Sterownik po uruchomieniu zeruje RO1-2 (chwytak), DO101-112, F1-32, R3-R5: chwytak musi być pusty.
- Na mocku `fanuc_gpio_controller` nie startuje (błąd w logu jest normalny), stąd `mock_robot:=true`.
- Programy odbierające obraz poza launchem (RViz, rosbag) potrzebują `FASTRTPS_DEFAULT_PROFILES_FILE` z `config/fastdds.xml`.
- Ogniskowa kamery w pliku jest prawdopodobnie ok. 4-5 % za duża.
- 2026-12-29 był alarm SYST-325 (błąd ładunku); masa narzędzia (schemat 1: 1,31 kg) nie została potwierdzona.

## Komendy do testów
Wszystko z katalogu repo:
```bash
source /opt/ros/jazzy/setup.bash && source ~/ws_fanuc/install/setup.bash
colcon build --packages-select robot_machining_controller && source install/setup.bash
(cd src/robot_machining_controller && python3 -m pytest test -q)      # oczekiwane: 38 passed, 2 xfailed
```
Mock, bez robota (równoległe próby: różne `ROS_DOMAIN_ID` i `TAG`):
```bash
# scenariusze: track | tilt | tremor | lost | box | hand
ROS_DOMAIN_ID=91 DUR=30 TAG=_a python3 ~/vision_robot_tests/follow_test.py mock hand
ROS_DOMAIN_ID=90 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST DELAY=0.04 UP=0.15 TAG=_a python3 ~/vision_robot_tests/move_test.py mock
```
Sama kamera, bez robota:
```bash
DUR=30 TAG=_x python3 ~/vision_robot_tests/record_marker.py
```
Prawdziwy robot, sterownik włączony, bez ruchu (zeruje wyjścia, patrz wyżej):
```bash
python3 ~/vision_robot_tests/detect_only.py
```
**Rusza prawdziwym robotem, tylko za zgodą użytkownika na tę konkretną próbę:**
```bash
DUR=30 TAG=_r4 python3 ~/vision_robot_tests/follow_test.py real
```
- Przed startem: AUTO, brak alarmów, pendant wyłączony, chwytak pusty, ktoś przy wyłączniku awaryjnym, marker ok. 44 cm od kamery.
- Skrypt rusza tylko, gdy cel jest stabilny, w strefie i do 150 mm / 20 deg od robota. Przerywa przy: błędzie lub E-stopie, > 150 mm/s,
  > 400 mm lub 30 deg od startu, wyjściu ze strefy, markerze < 0,25 m od kamery, zaniku danych, Ctrl+C.
- `move_test.py real` też rusza robotem i startuje tylko z pozy `HOME` wpisanej w skrypcie. Robot po próbie 3 stoi gdzie indziej
  (J1..J6 z pendanta: -54.96, 18.59, -36.24, -113.02, -60.44, -18.74).
- Alarmy kontrolera, tylko odczyt: `http://192.168.11.101/MD/ERRALL.LS` (historia, tam widać SYST-320), `ERRACT.LS` (aktywne).

## Następny krok
Propozycja złożona, użytkownik jeszcze jej nie zatwierdził:
1. W `robot_controller` ograniczyć przyspieszenie całego wektora prędkości, także przy zmianie kierunku, liniowo i kątowo. Matematyka do
   `pose_math.py` z testem (skok celu w przeciwną stronę: przyspieszenie w limicie, brak przestrzelenia). Limitów prędkości nie zmieniać.
   Usunąć wtedy komentarz `shortcut` w `timer_callback`.
2. Zapytać użytkownika o wydruk 100 mm. Zmiana: `marker_side_m` w `params.yaml` i `workpiece_position_detector.py`, README, CHANGELOG, `colcon build`.
3. Testy i `follow_test.py mock` (`hand`, `track`, `tilt`, `lost`, `box`); porównać zmiany prędkości przegubów przed i po.
4. Zapytać o zgodę na próbę na robocie z tablicą zamocowaną i sprawdzić `ERRALL.LS`, czy SYST-320 nie wrócił. Potem tablica w ręku.
