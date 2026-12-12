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
Podczas porównania luka może być uzupełniona tylko wtedy, gdy po obu jej
stronach znaleziono potwierdzone biny w promieniu 2° i ich odległości różnią
się najwyżej o 15 cm. Pojedynczy sąsiad ani krawędź głębi nie tworzą tła.

Niepoprawny odczyt z wiarygodnie przypisanym kątem wyklucza odpowiedni
przedział danego przejścia. Chwilowe wskazanie ruchu radaru nie wyklucza już
binu; rozbieżność między dwoma przejściami i niestabilność pomiarów LiDAR-u
odrzucają ruchomy obiekt.
Próbki bez wiarygodnej orientacji nie uczą mapy. Przy nawrocie opóźniona
próbka nie może zostać policzona w przeciwnym przejściu.
Mapa jest zamykana na końcu drugiego przejścia. Ramka dostarczona już po
zamrożeniu nie dopisuje ostatniego przedziału, więc mogą zostać luki
w pobliżu końca przejazdu.
Ruch zgłaszany radarem nie oznacza identyfikacji konkretnego obiektu
w wiązce LiDAR-u; stanowi ostrożne ograniczenie uczenia.

`MAP:FROZEN` oznacza zakończenie etapu. `BG` to liczba bezpośrednio
potwierdzonych przedziałów, `COVER` ich procent z 181. `READY` jest ustawiane,
gdy co najmniej 145 binów jest potwierdzonych bezpośrednio i wszystkie kąty
mają tło bezpośrednie albo bezpiecznie interpolowane z obu stron. Wartość
`READY:0` oznacza, że nie ma jeszcze wiarygodnego tła dla całego zakresu PAN;
pojedyncze potwierdzone biny nadal mogą być porównywane.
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

## Maszyna stanów i lokalizacja celu

Po zakończeniu mapowania jedynym źródłem wykrycia w SCAN jest LiDAR. Pomiar
musi różnić się od potwierdzonego tła o co najmniej `BACKGROUND_THRESHOLD_CM`
(30 cm). Trzy kolejne próbki muszą być spójne: kąt nie może przeskoczyć o więcej
niż 3°, a odległość o więcej niż 15 cm. Radar C4001 nie wyzwala zatrzymania,
bo mierzy prędkość radialną i nie wskazuje dokładnego kąta.

Po wykryciu PAN zatrzymuje się i w VERIFY czeka na ustabilizowanie serwa.
Dwa świeże pomiary LiDAR-u różniące się od tła potwierdzają foreground i
bezpośrednio uruchamiają TRACK. Jeśli potwierdzenie nie nadejdzie w ciągu
`SERVO_SETTLE_MS + VERIFY_DURATION_MS`, system rozpoczyna LOCALIZE od kąta
wykrycia zamiast ignorować zdarzenie.

W TRACK PAN pozostaje nieruchomy na ostatnim kącie, przy którym LiDAR widział
foreground. Każda nowa próbka z różnicą względem tła zeruje licznik utraty.
Trzy kolejne próbki bez foreground albo brak świeżej ramki przez 300 ms kończą
TRACK. Nie ma już automatycznego omiatania ±15° w stanie TRACK.

Po utracie LOCALIZE od razu przeszukuje krótkie odcinki naprzemiennie po obu
stronach: najpierw 4° w preferowanym kierunku, potem 4° w przeciwnym, następnie
8°/8° i tak dalej do 30°. Dzięki temu przy błędnym pierwszym kierunku nie
przejeżdża całego zakresu, zanim sprawdzi drugą stronę. Dwa spójne pomiary
foreground zebrane w ruchu zatrzymują PAN na zmierzonym kącie i przywracają
TRACK. Dopiero po bezskutecznym sprawdzeniu obu stron system przechodzi do LOST,
a po rozszerzonym przeszukiwaniu wraca do SCAN.

Preferowany kierunek pochodzi z ostatniej zmiany kąta celu, a gdy jest dostępna
co najmniej piątka zaakceptowanych obserwacji — może go wesprzeć znak prędkości
kątowej filtru. Przy pierwszej detekcji kierunek początkowy wynika z kierunku
bieżącego przejścia skanu. Filtr nie przesuwa wieży podczas zatrzymania na celu.

```mermaid
stateDiagram-v2
    [*] --> SCAN
    SCAN --> SCAN: dojazd / pierwszy skan / drugi skan / mapa zamrożona
    SCAN --> VERIFY: po mapowaniu; 3 spójne pomiary LiDAR z foreground
    VERIFY --> TRACK: 2 świeże pomiary LiDAR z foreground
    VERIFY --> LOCALIZE: brak potwierdzenia po stabilizacji i timeout
    TRACK --> LOCALIZE: 3 próbki bez foreground albo LiDAR nieświeży >300 ms
    LOCALIZE --> TRACK: ponowne wykrycie foreground podczas przeszukiwania
    LOCALIZE --> LOST: wyczerpanie obu stron do 30°
    LOST --> TRACK: 3 spójne pomiary foreground
    LOST --> SCAN: wyczerpanie sektorów
```

## Lokalizacja, TRACK i filtr Kalmana

TRACK oznacza zatrzymanie PAN i sprawdzanie LiDAR-em, czy foreground nadal
znajduje się na wiązce. Po utracie system sprawdza rosnące przesunięcia po obu
stronach, naprzemiennie co 4°. Oznacza to śledzenie przez
zatrzymaj–sprawdź–szukaj–zatrzymaj; nie jest to ciągłe podążanie za osobą podczas
nieprzerwanego ruchu.

Filtr Kalmana estymuje kąt i prędkość kątową z zaakceptowanych obserwacji.
Kierunek filtru jest brany pod uwagę dopiero po `TRACK_FILTER_MIN_OBSERVATIONS`
(5) obserwacjach. Gdy PAN stoi, powtarzane odczyty z jednego kąta nie niosą
informacji o ruchu kątowym, więc estymata nie steruje ruchem w TRACK.

Dopiero po wyczerpaniu tej lokalnej ścieżki system przechodzi do LOST i
przeszukuje kolejno ±8°, ±15° oraz ±30°, po 4 s na etap. Jeśli nadal nie
odzyska celu w ciągu 12 s, wraca do SCAN. Kąt celu jest liczony z pomiarów
LiDAR-u, a filtr Kalmana estymuje jego dalszy ruch między pomiarami.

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
- Druga linia `[TRACKING]`: `TARGET`/`ANG`/`DIST`, `RANGE`, przypisanie
  orientacji `ASSOC` oraz parametry filtru:
  `KF_VALID`, `KF_ANGLE`, `KF_OMEGA` [deg/s], `PRED`,
  `EST_SD` i `PRED_SD` [deg]. SD oznacza odchylenie standardowe, nie wariancję.
  Ujemna prędkość, także -0,5°/s, zachowuje znak. `KF_VALID:0` oznacza
  brak użytecznej estymacji. `TARGET`/`ANG`/`DIST` opisują wyłącznie
  potwierdzony cel; kąt kandydata nie jest wysyłany ani zapisywany w tabeli MATLAB-a.

Przydatne liczniki: `BAD` — błędne lub przerwane ramki parsera,
`DROP_B` — utracone bajty transportu, `MB_SKIP` — poprawne ramki zastąpione
nowszym pomiarem przed odczytem migawki przez TowerTask.
`WIRE_LOST:NA` informuje, że bez numerów sekwencyjnych nie można wyliczyć
dokładnej liczby brakujących ramek na przewodzie.
`ERR`, `REARM`, `CFG` dotyczą UART, wznawiania odbioru i transmisji
konfiguracji radaru; odpowiedź Done nie jest potwierdzana.

Zdarzenia `[FSM]`, `[VERIFY]`, `[MAPPING]` i `[TARGET]`
mają znaczniki `t` [ms] i numer `seq`. `PREVIOUS_MS` mierzy czas
poprzedniego stanu. `TRIGGER`/`SRC` opisuje źródło zdarzenia; obecnie tylko
LiDAR może uruchomić VERIFY. `RESULT` podaje wynik weryfikacji. TRACK → LOCALIZE oznacza
rozpoczęcie szukania od ostatniego kąta (`TARGET_SEARCH`), a LOCALIZE → LOST
oznacza wyczerpanie lokalnego zakresu (`TARGET_LOST`). Odzyskanie TRACK z
LOCALIZE lub LOST jest oznaczane `TARGET_RECOVERED`.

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
| Ruch | `SCAN_HALF_CYCLE_MS=8000`, `CONTROL_PERIOD_MS=20`, `PAN_MAX_SPEED_TENTHS_S`, `SEARCH_SPEED_TENTHS_S=360` (36°/s), `TRACK_FILTER_MIN_OBSERVATIONS=5` |
| LOCALIZE | naprzemienne kroki ±4°, rosnące do `LOCALIZE_SEARCH_RANGE_TENTHS=300` (30°); `LOCALIZE_DIRECTION_MIN_TENTHS_S=5` |
| Opóźnienia i orientacja | `SERVO_SETTLE_MS=200`, `SERVO_LAG_MS`, `LIDAR_TRANSPORT_DELAY_MS`, `RADAR_TRANSPORT_DELAY_MS`, `ANGLE_UNCERTAINTY_TENTHS` |
| Mapa | `BACKGROUND_CONFIRM_PASSES=2`, `BACKGROUND_STABLE_TOLERANCE_CM=15`, `BACKGROUND_THRESHOLD_CM=30`, `BACKGROUND_READY_MIN_BINS=145` |
| VERIFY | `VERIFY_DURATION_MS=500`, `VERIFY_MIN_LIDAR_SAMPLES=2`, `LOCALIZE_MIN_LIDAR_SAMPLES=2`, `VERIFY_LIDAR_COHERENCE_CM=15` |
| Ograniczenie powtórzeń | `EVENT_COOLDOWN_MS` |
| Śledzenie i utrata | `TRACK_LOST_SAMPLES=3`, `TRACK_SENSOR_STALE_MS=300`, `TARGET_ASSOCIATION_*`, `LOST_STAGE_MS=4000`, `LOST_SEARCH_RANGE_*_TENTHS` |
| Kalman Q/R | `KALMAN_ACCEL_VARIANCE=25` [(deg/s²)²], `KALMAN_MEASUREMENT_VARIANCE=4` [deg²] |
| Początkowa P | `KALMAN_INITIAL_ANGLE_VARIANCE=4` [deg²], `KALMAN_INITIAL_RATE_VARIANCE=400` [(deg/s)²] |
| Kalman: zabezpieczenia | `KALMAN_INNOVATION_GATE_SIGMA=3`, `KALMAN_MAX_COVARIANCE`, `KALMAN_HOLD_ANGLE_VARIANCE_RATE`, `KALMAN_HOLD_RATE_VARIANCE_RATE` |

Kalibrację krańców i opóźnień wykonaj przed strojeniem Q/R.
R=4 odpowiada początkowo odchyleniu pomiaru kąta 2°, ale nie jest zmierzoną
dokładnością prototypu. Wszystkie wartości Q/R/P i progi detekcji wymagają
strojenia eksperymentalnego. Przy pracy bez drugiego serwa ustaw
`TILT_ENABLE=0` przed kompilacją.

Radar zgłasza `Obiekt:1`, gdy widzi odbicie w swoim polu widzenia. W tej wersji
radar nie inicjuje przejścia do VERIFY ani nie wyznacza azymutu celu. O wykryciu
i utracie decyduje zmiana odległości LiDAR-u względem mapy.

## Testy logiki i próby sprzętowe

Logika obejmuje mapowanie dwóch przejść, spójność i zamrożenie mapy, VERIFY,
bezpośrednie zainicjowanie TRACK, filtr Kalmana, utratę danych i powrót do skanowania.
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
