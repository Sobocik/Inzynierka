# Uruchomienie systemu PAN–TILT

## Sprzęt i kompilacja

Konfiguracja STM32F446RE / NUCLEO-F446RE pozostaje zgodna z projektem CubeMX:

| Funkcja | Interfejs i piny STM32 | Parametry |
| --- | --- | --- |
| TFmini-S | USART1: PA9 TX, PA10 RX | 115200, 8N1 |
| C4001 | UART4: PC10 TX, PC11 RX | 9600, 8N1 |
| Terminal | USART2: PA2 TX, PA3 RX | 115200, 8N1 |
| PAN MG90S | PB6 / TIM4 CH1 | PWM 50 Hz |
| TILT MG90S | PB7 / TIM4 CH2 | PWM 50 Hz |

TIM4 ma preskaler 83 i ARR 19999. Przy obecnym zegarze timera 84 MHz
jeden takt oznacza 1 µs, a okres PWM wynosi 20 ms. Sterownik sprawdza
te warunki przed uruchomieniem PWM. Nie zmieniaj pinów ani szybkości UART
w celu dostrajania algorytmu.

Serwa zasilaj z przygotowanego zasilacza; połącz jego masę z masą serw
i GND STM32. PAN używa wstępnie 500–2500 µs, środek 1500 µs.
TILT ma ostrożniejszy zakres 1000–2000 µs dla projektowych 0–90°;
początkowe 45° odpowiada 1500 µs. **Wszystkie kąty są zadane, bez pomiaru
położenia wału. Zakresy impulsów wymagają kalibracji konkretnego mechanizmu.**
Przerwij próbę, jeżeli serwo stale buczy na krańcu lub dobija do ogranicznika.

Zbuduj i wgraj projekt standardowym sposobem w STM32Cube IDE albo,
przy narzędziach CMake/Ninja/ARM GCC dostępnych w PATH, wykonaj:

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

Wynikiem są `build/Debug/Sobocik.elf` i `build/Debug/Sobocik.bin`.
Otwórz terminal szeregowy z parametrami z tabeli. Kod własny jest w osobnych
modułach oraz sekcjach `USER CODE`; własne źródła dodaje główny `CMakeLists.txt`.

## Uruchomienie mapowania i skanowania

1. PAN zaczyna od środka i dojeżdża do 0° — przy obecnych impulsach około 4 s.
   Ten dojazd nie jest przejściem mapowania. TILT pozostaje na zadanych 45°.
2. `MAP_FIRST_SWEEP`: dokładnie jedno przejście 0° → 180° w 8 s tworzy
   profil wstępny. Żaden punkt nie jest jeszcze potwierdzonym tłem.
3. `MAP_SECOND_SWEEP`: przejście 180° → 0° w 8 s porównuje profile.
4. `MAP_FROZEN`: po drugim przejściu potwierdzona mapa zostaje zamrożona.
   Normalny SCAN kontynuuje 0° → 180° → 0°, po 8 s w każdą stronę,
   czyli 22,5°/s i 16 s na pełny cykl bez zatrzymań.

W obu przejściach inicjalizacyjnych normalne VERIFY, lokalizacja i śledzenie
są wyłączone. Kolejne pełne skany nie dopisują nowych przeszkód do tła.
Oryginalny nieblokujący przebieg ruchu pozostaje w `scan_motion.c`.
TowerTask aktualizuje sterowanie co 20 ms, niezależnie od wydruków konsoli.

### Warunki potwierdzenia tła

Mapa ma 181 przedziałów po 1°. Każdy punkt przechowuje osobne dane
pierwszego i drugiego przejścia. Kilka próbek z jednego przejścia służy
kontroli spójności, nigdy zwiększeniu liczby niezależnych potwierdzeń.

Punkt może zostać tłem tylko wtedy, gdy oba przejścia dają poprawne,
zgodne wyniki. Rozrzut odczytów wewnątrz każdego przejścia oraz różnica
reprezentatywnych odległości między przejściami muszą mieścić się
w `BACKGROUND_STABLE_TOLERANCE_CM` — początkowo 15 cm.
Brak, niezgodność albo wykluczenie danych pozostawia punkt niepotwierdzony.
Nie wypełniamy luk sąsiednimi odległościami.

Niepoprawny odczyt z wiarygodnie przypisanym kątem albo wskazanie ruchu
podczas inicjalizacji wyklucza odpowiedni przedział danego przejścia.
Próbki bez wiarygodnej orientacji nie uczą mapy. Przy nawrocie opóźniona
próbka nie może zostać policzona w przeciwnym przejściu.
Mapa jest zamykana na końcu drugiego przejścia. Ramka dostarczona już po
zamrożeniu nie dopisuje ostatniego przedziału, więc mogą zostać luki
w pobliżu końca przejazdu.
Ruch zgłaszany radarem nie oznacza identyfikacji konkretnego obiektu
w wiązce LiDAR-u; stanowi ostrożne ograniczenie uczenia.

`MAP:FROZEN` oznacza zakończenie etapu, a nie kompletność mapy.
`BG` to liczba potwierdzonych przedziałów, `COVER` ich procent z 181,
a `READY` oznacza dostępność przynajmniej jednego dostatecznie długiego
spójnego sektora (domyślnie co najmniej pięć kolejnych przedziałów).
Każdy kierunek nadal wymaga własnego potwierdzonego tła. Nie wymagamy 181/181.
Mapa jest w statycznej pamięci RAM; reset ją kasuje.

### Ponowne mapowanie

Program udostępnia bezpieczne żądanie z kontekstu zwykłego zadania aplikacji:

```c
#include "tower_control.h"
bool queued = TowerControl_RequestBackgroundRemap();
```

Wartość true oznacza przyjęcie do statycznej kolejki, nie zakończenie
mapowania. Powtarzane oczekujące żądania są scalane. Tylko TowerTask wywołuje
`SystemFsm_RequestBackgroundRemap()`; ponowne mapowanie rozpoczyna się
na bezpiecznej granicy 0° podczas normalnego SCAN. Żądania podczas trwającej
inicjalizacji nie rozpoczynają jej od nowa. Nie dodano przycisku ani komendy UART.
Przy zatrzaśniętej awarii napędu żądanie nie uruchamia silników.

## Maszyna stanów i uproszczone VERIFY

Po zakończeniu mapowania podejrzenie zmiany względem tła lub wiarygodnego
ruchu radaru zatrzymuje skanowanie. VERIFY:

1. Utrzymuje zapisany kąt i kierunek skanowania.
2. Czeka `SERVO_SETTLE_MS = 200` ms.
3. Zbiera nowe próbki przez `VERIFY_DURATION_MS = 500` ms.
4. Sprawdza świeżość, unikalne znaczniki czasu, poprawność i orientację.
5. Kończy obserwację bez wielokrotnych ponowień VERIFY.

| Wynik w telemetrii | Znaczenie i następny krok |
| --- | --- |
| `SEARCH_LIDAR` | Co najmniej dwa nowe, spójne pomiary nadal wykazują zmianę potwierdzonego tła. ACQUIRE zaczyna lokalnie w pobliżu tego kierunku, domyślnie ±8°. |
| `SEARCH_RADAR` | Co najmniej trzy nowe wskazania nadal potwierdzają obecność i ważną prędkość radialną powyżej progu. ACQUIRE obejmuje szeroki sektor, domyślnie ±50° względem kierunku radaru przy wykryciu. |
| `NO_CONFIRM` | Zdarzenie nie utrzymało się; powrót do SCAN. |
| `UNKNOWN` | Dane nie pozwalają potwierdzić zdarzenia; powrót do SCAN z diagnostyką. |

Przy potwierdzeniu obu źródeł pierwszeństwo ma przeszukanie szerokiego
sektora radaru. VERIFY potwierdza potrzebę poszukiwania, a nie ruch ani
tożsamość powierzchni widzianej LiDAR-em. Radar może widzieć poruszającego
się człowieka, gdy LiDAR patrzy na doniczkę. Podobne odległości nie
ustanawiają tożsamości celów. Sama obecność w radarze nie oznacza ruchu.

Po powrocie do zapisanego kąta i stabilizacji skanowanie kontynuuje
zapisany kierunek bez nadrabiania pauzy skokiem położenia. Pauza wydłuża
czas całego przejścia, lecz nie zmienia zadanej prędkości ruchu.
`EVENT_COOLDOWN_MS` i `LIDAR_REPEAT_SUPPRESSION_MS` ograniczają ponowne
zatrzymywanie na tym samym niezmiennym wykryciu.

```mermaid
stateDiagram-v2
    [*] --> SCAN
    SCAN --> SCAN: dojazd / pierwszy skan / drugi skan / mapa zamrożona
    SCAN --> VERIFY: dopiero po mapowaniu; zmiana tła lub ruch radaru
    VERIFY --> ACQUIRE: SEARCH_LIDAR lub SEARCH_RADAR
    VERIFY --> SCAN: NO_CONFIRM lub UNKNOWN
    ACQUIRE --> TRACK: spójne obserwacje i przemieszczenie
    ACQUIRE --> SCAN: limit 12 s
    TRACK --> LOST: brak obserwacji przez 2,5 s
    LOST --> TRACK: potwierdzone odzyskanie
    LOST --> SCAN: wyczerpanie sektorów
```

## Lokalizacja, TRACK i filtr Kalmana

ACQUIRE kojarzy kandydatów z lokalnych przejść LiDAR-u, zachowuje bramki
odległości i kąta oraz wymaga kilku spójnych obserwacji z różnych przejazdów
i przesłanek przemieszczenia. Sam nowy nieruchomy obiekt nie powinien
uruchomić TRACK. Sektor jest ograniczony do 0–180°, prędkość ruchu serwa
pozostaje ograniczona, a lokalizacja ma limit 12 s.

TRACK zachowuje lokalne skanowanie ±8°. Kalman nie zastępuje poszukiwania:
jednopunktowy TFmini-S nie wskazuje, po której stronie wiązki odszedł cel.
Filtr otrzymuje zaakceptowane kąty obserwacji LiDAR-u, nie bezpośrednio PWM
i nie fikcyjny azymut radaru.

`kalman_filter.c` implementuje liniowy model stałej prędkości kątowej:

```text
x = [theta, omega]^T                    theta [deg], omega [deg/s]
F = [[1, dt], [0, 1]]                  dt z rzeczywistych znaczników czasu [s]
H = [1, 0]
Q = q * [[dt^4/4, dt^3/2], [dt^3/2, dt^2]]
R = KALMAN_MEASUREMENT_VARIANCE
P0 = diag(KALMAN_INITIAL_ANGLE_VARIANCE, KALMAN_INITIAL_RATE_VARIANCE)

x- = F*x
P- = F*P*F^T + Q
y = z - H*x-
S = H*P-*H^T + R
K = P-*H^T / S
x+ = x- + K*y
P+ = (I-KH)*P-*(I-KH)^T + K*R*K^T
```

Q opisuje losowe przyspieszenie kątowe w kroku, a R wariancję pomiaru
kąta. Używana jest pełna macierz P 2×2 i postać Josepha.
Implementacja kontroluje skończoność liczb, wariancje, symetrię i spójność
kowariancji oraz ogranicza kąt i prędkość kątową. Bramkowanie innowacji
odrzuca odczyty zbyt odległe względem przewidywanej niepewności.

Korekta filtru następuje wyłącznie po nowej, zaakceptowanej obserwacji.
Powtórne odczytanie tej samej próbki lub statusu nie wykonuje kolejnej korekty.
Nie istnieje drugi niezależny model predykcji azymutu z różnicy dwóch kątów.

Projekcja do sterowania i poszukiwania bez nowego pomiaru jest ograniczona
do 500 ms od ostatniej obserwacji. TRACK prosi o prognozę z wyprzedzeniem
150 ms względem bieżącej chwili (`TARGET_STEERING_LEAD_MS`), w granicy
tego horyzontu. Po przekroczeniu horyzontu przewidywany
kąt nie ucieka dalej, a niepewność wzrasta. Zwykła korekta nową obserwacją
uwzględnia rzeczywisty odstęp czasu; LOST stosuje ograniczone podtrzymanie
prognozy. Brak danych nie jest nowym pomiarem celu.

Po 2,5 s bez obserwacji LOST przeszukuje kolejno ±8°, ±15° i ±30°,
po 4 s na etap. Ponowne zgodne obserwacje mogą odzyskać TRACK.
Po wyczerpaniu czasu następuje kontrolowany powrót do SCAN.

Obecny konserwatywny algorytm nadal wymaga potwierdzonego tła w obserwowanym
sektorze. Niedostateczne pokrycie może uniemożliwić lokalizację mimo
sygnału radaru. Nie ma gwarancji tożsamości dwóch nakładających się celów.
Wyszukiwanie pozostaje jednowymiarowe w PAN; TILT utrzymuje stały kąt.
Zasięg śledzenia 10 m i działanie w ograniczonej widoczności pozostają
celami do weryfikacji na fizycznym stanowisku. Nie zastosowano PID.
Wyjście LASER pozostaje nieużywane, z dotychczasowym stanem początkowym niskim.

## Diagnostyka i zadania FreeRTOS

Działają cztery zadania: `TFminiTask`, `C4001Task`, `TowerTask`
i niżej priorytetowe `defaultTask`. TowerTask jest jedynym właścicielem
FSM i poleceń napędu; zapis PWM wykonuje sterownik serw.
Kolejki ostatnich próbek i stanu chronią współdzielone dane.
Mapa i historia są statyczne, poza stosami zadań.
Odbiór UART, piny, TIM4 oraz priorytety przerwań pozostają zachowane.

Podsumowanie jest wysyłane jako dwa składniki co 1 s:

- Pierwsza linia: pomiary i błędy czujników, `Stan`, `MAP`, `BG`,
  `COVER`, `READY`, `HERE`, `BG_CM`, `CONF`, `FAULT`,
  ostatni wynik `VERIFY`, numer `VERIFY_N`, źródło `SRC`,
  kąty zadane PAN/TILT i kierunek skanowania.
- Druga linia `[TRACKING]`: `CAND`/`CAND_ANG`, `TARGET`/`ANG`/`DIST`,
  `RANGE`, przypisanie orientacji `ASSOC` oraz parametry filtru:
  `KF_VALID`, `KF_ANGLE`, `KF_OMEGA` [deg/s], `PRED`,
  `EST_SD` i `PRED_SD` [deg]. SD oznacza odchylenie standardowe, nie wariancję.
  Ujemna prędkość, także -0,5°/s, zachowuje znak. `KF_VALID:0` oznacza
  brak użytecznej estymacji, a `TARGET:0` brak aktualnie potwierdzonego śledzenia.

Przydatne liczniki: `BAD` — błędne lub przerwane ramki parsera,
`DROP_B` — utracone bajty transportu, `MB_SKIP` — poprawne ramki zastąpione
nowszym pomiarem przed odczytem migawki przez TowerTask.
`WIRE_LOST:NA` informuje, że bez numerów sekwencyjnych nie można wyliczyć
dokładnej liczby brakujących ramek na przewodzie.
`ERR`, `REARM`, `CFG` dotyczą UART, wznawiania odbioru i transmisji
konfiguracji radaru; odpowiedź Done nie jest potwierdzana.

Zdarzenia `[FSM]`, `[VERIFY]`, `[MAPPING]`, `[CANDIDATE]` i `[TARGET]`
mają znaczniki `t` [ms] i numer `seq`. `PREVIOUS_MS` mierzy czas
poprzedniego stanu. `TRIGGER`/`SRC` rozróżnia LIDAR, RADAR i oba źródła;
`RESULT` podaje wynik uproszczonej weryfikacji. Przejścia TRACK → LOST
i LOST → TRACK są dodatkowo oznaczone TARGET_LOST / TARGET_RECOVERED.

TowerTask publikuje zdarzenia do kolejki bez oczekiwania. USART2 obsługuje
wyłącznie defaultTask. Bufory linii mają 800 i 512 bajtów; maksymalny czas
samego przesłania tych składników przy 115200 bit/s to około 70 i 45 ms,
a każda transmisja HAL ma limit 100 ms. To nie jest pomiar opóźnień na płytce.
`EVT_DROP` oznacza przepełnienie logów, `TX_ERR` błędy konsoli.
`CONTROL_MAX_GAP_MS` i `LATE_TICKS` pozwalają sprawdzić harmonogram
na urządzeniu; późny cykl oznacza odstęp większy niż 20+2 ms.
Błąd PWM zatrzaskuje `ACTUATOR_FAULT`, wyłącza polecenia napędu
i zatrzymuje postęp FSM, pozostawiając odczyty czujników oraz logowanie aktywne.

## Strojenie

Główne ustawienia są w `Core/Inc/system_config.h`.
Kąty `*_TENTHS` mają jednostkę 0,1°.

| Grupa | Parametry początkowe / nazwy |
| --- | --- |
| Mechanika | `PAN_PWM_*`, `TILT_PWM_*`, `TILT_START_DEG_TENTHS`, `TILT_ENABLE` |
| Ruch | `SCAN_HALF_CYCLE_MS=8000`, `CONTROL_PERIOD_MS=20`, `PAN_MAX_SPEED_TENTHS_S`, `SEARCH_SPEED_TENTHS_S` |
| Opóźnienia i orientacja | `SERVO_SETTLE_MS=200`, `SERVO_LAG_MS`, `LIDAR_TRANSPORT_DELAY_MS`, `RADAR_TRANSPORT_DELAY_MS`, `ANGLE_UNCERTAINTY_TENTHS` |
| Mapa | `BACKGROUND_CONFIRM_PASSES=2`, `BACKGROUND_STABLE_TOLERANCE_CM=15`, `BACKGROUND_THRESHOLD_CM=30`, `BACKGROUND_READY_MIN_BINS` |
| VERIFY | `VERIFY_DURATION_MS=500`, `VERIFY_MIN_LIDAR_SAMPLES=2`, `VERIFY_MIN_RADAR_SAMPLES=3`, `VERIFY_LIDAR_COHERENCE_CM`, `RADAR_MOTION_MIN_CMS` |
| Ograniczenie powtórzeń | `EVENT_COOLDOWN_MS`, `LIDAR_REPEAT_SUPPRESSION_MS` |
| Śledzenie i utrata | `TARGET_CONFIRM_PASSES`, `TARGET_ASSOCIATION_*`, `TARGET_STEERING_LEAD_MS=150`, `TARGET_PREDICTION_HORIZON_MS=500`, `TRACK_LOST_MS=2500`, `LOST_STAGE_MS=4000`, `LOST_SEARCH_RANGE_*_TENTHS` |
| Kalman Q/R | `KALMAN_ACCEL_VARIANCE=25` [(deg/s²)²], `KALMAN_MEASUREMENT_VARIANCE=4` [deg²] |
| Początkowa P | `KALMAN_INITIAL_ANGLE_VARIANCE=4` [deg²], `KALMAN_INITIAL_RATE_VARIANCE=400` [(deg/s)²] |
| Kalman: zabezpieczenia | `KALMAN_INNOVATION_GATE_SIGMA=3`, `KALMAN_MAX_COVARIANCE`, `KALMAN_HOLD_ANGLE_VARIANCE_RATE`, `KALMAN_HOLD_RATE_VARIANCE_RATE` |

Kalibrację krańców i opóźnień wykonaj przed strojeniem Q/R.
R=4 odpowiada początkowo odchyleniu pomiaru kąta 2°, ale nie jest zmierzoną
dokładnością prototypu. Wszystkie wartości Q/R/P i progi detekcji wymagają
strojenia eksperymentalnego. Przy pracy bez drugiego serwa ustaw
`TILT_ENABLE=0` przed kompilacją.

## Testy logiki i próby sprzętowe

Testy korzystają z rzeczywistych modułów C, obejmując mapowanie dwóch
przejść, spójność i zamrożenie mapy, uproszczone VERIFY, kojarzenie kandydatów,
filtr Kalmana, utratę danych i powrót do skanowania.
Uruchomienie lokalnego środowiska z Unicorn:

```powershell
./build/test-python/Scripts/python.exe tests/run_logic_tests.py --gcc 'C:/Users/szymo/AppData/Local/stm32cube/bundles/gnu-tools-for-stm32/14.3.1+st.2/bin/arm-none-eabi-gcc.exe'
```

Przy odtwarzaniu środowiska użyj Python 3 oraz `tests/requirements.txt`.
Wariant natywny, jeśli jest dostępny kompilator C:

```text
gcc -std=c11 -Wall -Wextra -Werror -ICore/Inc tests/test_system.c Core/Src/scan_motion.c Core/Src/motion_history.c Core/Src/background_map.c Core/Src/object_detection.c Core/Src/target_tracking.c Core/Src/kalman_filter.c Core/Src/system_fsm.c Core/Src/sensor_protocol.c -lm -o build/test_system
```

Następnie uruchom `build/test_system` albo `build/test_system.exe`;
kod zakończenia 0 oznacza sukces. Unicorn wykonuje kod Thumb modułów,
ale nie emuluje fizyki serw ani urządzeń UART. Sukces tych testów nie oznacza
testu na STM32. Ostateczne wyniki kompilacji i testów należy podawać
na podstawie faktycznego wykonania aktualnej wersji.

Próby fizyczne wykonaj kolejno:

1. Zapisz czasy i położenia przy dojeździe oraz obu przejściach mapowania.
   Sprawdź PHASE pierwszego i drugiego skanu, potem FROZEN.
2. Przy nieruchomym otoczeniu zanotuj BG/COVER/READY. Powtórz próbę
   z ruchem podczas inicjalizacji — skażone lub nieznane punkty nie powinny
   zostać potwierdzone.
3. Wprowadź nową przeszkodę po mapowaniu. Mapa ma pozostać bez zmian.
   Sprawdź spójne wskazania LiDAR-u oraz sytuację radarowego ruchu poza
   wiązką LiDAR-u. Zapisz źródło i wynik VERIFY, bez utożsamiania go z TRACK.
4. Dla poruszającego się celu zbierz KF_ANGLE, KF_OMEGA, PRED i obie SD.
   Porównaj je z pomiarami odniesienia; sama gładkość wykresu nie dowodzi
   poprawności estymacji. Sprawdź wartości odstające i krótkie zasłonięcie.
5. Usuń cel i obserwuj LOST, odzyskanie oraz powrót do SCAN.
   Oddzielnie odłącz strumienie czujników; sprawdź świeżość i cykle sterowania.
6. Zwykłym wywołaniem API aplikacji zgłoś remap i sprawdź ponowne dwa przejścia
   od granicy 0°. Sprawdź także CONTROL_MAX_GAP_MS i LATE_TICKS z telemetrią.

Nowym modułem matematycznym jest `Core/Inc/kalman_filter.h` /
`Core/Src/kalman_filter.c`. Zmieniono mapę, VERIFY, integrację FSM/trackera,
diagnostykę i testy. Sterowniki UART, piny, okres PWM oraz cztery zadania
zachowują dotychczasową organizację. Nie ma pełnego śledzenia osi TILT
ani regulatora PID.
