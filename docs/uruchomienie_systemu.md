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

## Zachowanie po uruchomieniu

1. PAN zaczyna od środka i stopniowo dojeżdża do początku zakresu — przy obecnych
   impulsach około 4 s. TILT pozostaje w stałej pozycji początkowej.
2. `SCAN` wykonuje 0° → 180° w 8 s i powrót w 8 s. Oryginalny przebieg
   zachowano w `scan_motion.c`; pełny cykl bez zatrzymań trwa 16 s.
3. Przy podejrzeniu zmiany tła lub utrzymującym się wskazaniu ruchu radaru
   `VERIFY` zatrzymuje głowicę, czeka na stabilizację i zbiera około 1 s danych.
4. `STATIC` wzmacnia kandydaturę nieruchomego tła i wraca do skanowania.
   `UNKNOWN` nie uczy mapy; po ograniczonej liczbie prób wraca do skanowania.
   `MOVING` rozpoczyna `ACQUIRE`.
5. `ACQUIRE` szuka kierunku wąską wiązką LiDAR-u. Dopiero kilka zgodnych
   obserwacji z oddzielnych przejść może uruchomić `TRACK`.
6. `TRACK` lokalnie przeszukuje otoczenie kierunku celu, początkowo ±8°.
   Prosta predykcja z różnicy kąta i czasu jest dostępna po zebraniu historii.
7. Brak wiarygodnych obserwacji prowadzi do `LOST`: poszukiwanie ±8°, ±15°,
   następnie ±30°. Po wyczerpaniu czasu system wraca do `SCAN`.

Zatrzymanie na `VERIFY` wydłuża czas całego przejścia; 8 s dotyczy czasu ruchu.
Po powrocie do zapisanego kąta i stabilizacji skanowanie kontynuuje zapisany
kierunek, bez nadrabiania czasu zatrzymania skokiem położenia.

## Mapa i ograniczenia lokalizacji

Mapa zawiera 181 przedziałów PAN po 1°. Punkt zostaje potwierdzony po
co najmniej trzech zgodnych obserwacjach w **różnych przejściach**.
Pierwsza ramka ani wielokrotne pomiary w tym samym przejściu nie tworzą
potwierdzonego tła. Niepoprawne i niejednoznaczne dane nie uczą mapy;
przelotna zmiana nie nadpisuje potwierdzonego punktu.

Na początek pozostaw nieruchome otoczenie przez co najmniej trzy przejścia.
`BG` pokazuje liczbę potwierdzonych punktów. Przy braku danych, słabym sygnale
lub ruchu w otoczeniu część mapy może pozostać nieznana. Mapa jest w statycznej
pamięci RAM i znika po resecie; nie jest zapisywana do Flash.

**Obecny konserwatywny algorytm ACQUIRE/TRACK wymaga zmiany względem
potwierdzonego tła.** Przy zimnej lub niepełnej mapie może rozpoznać potencjalny
ruch, ale nie musi potwierdzić kierunku ani przejść do TRACK. To zamierzone
ograniczenie wiarygodności, a nie potwierdzenie braku obiektu.

C4001 nie podaje kąta. Ruch w jego szerokim sektorze nie oznacza ruchu
powierzchni mierzonej wąską wiązką TFmini-S. Stabilna doniczka w LiDAR-ze
i ruch w radarze dają niejednoznaczne wykrycie. Obrót samej głowicy również
może wpływać na radar; rozstrzygająca obserwacja odbywa się po zatrzymaniu.
System nie ma rozpoznawania obiektów, gwarancji ich tożsamości przy nakładaniu
się ani pomiaru elewacji z radaru. Wyszukiwanie jest obecnie jednowymiarowe
w PAN, przy stałym TILT. Zasięg śledzenia 10 m pozostaje celem doświadczalnym.
Klasyfikacja STATIC oznacza prawdopodobną nieruchomość w zebranych danych;
stała odległość i brak prędkości radialnej nie dowodzą braku ruchu poprzecznego.

## Telemetria i zadania

Wydruk co 1 s zawiera odległości i statusy czujników oraz:

- `Stan`: SCAN, VERIFY, ACQUIRE, TRACK lub LOST.
- `VERIFY`: ostatnią klasyfikację; poza VERIFY nie oznacza nowego wyniku.
- `BG`: liczbę potwierdzonych przedziałów z 181.
- `FAULT`: maskę brakujących/niepoprawnych danych — 1 LiDAR, 2 radar, 3 oba.
  Brak wiarygodnego przypisania kąta także wyłącza użycie LiDAR-u w algorytmie.
- Bit 4 `FAULT` sygnalizuje różnicę odległości radaru i LiDAR-u ponad próg;
  może to oznaczać dwa różne obiekty, nie wymusza wspólnej interpretacji celu.
- `HERE`, `CONF`: dostępność i wiarygodność potwierdzonego tła przy aktualnym kącie.
- `Kat_zad`, `TILT`, `EN`: kąty zadane oraz informację, czy TILT jest włączony.
- `TARGET`, `ANG`, `DIST`: ważność śledzenia oraz ostatni kierunek i dystans celu.
  Przy `TARGET:0` ostatnie wartości nie oznaczają aktualnego położenia obiektu.
- `RANGE`: promień poszukiwania w dziesiątych stopnia, np. 80 oznacza 8°.
- `ASSOC`: ważność powiązania próbki z orientacją oraz szacowany czas pomiaru.
- `BAD`, `DROP`, `ERR`, `REARM`: diagnostykę parsowania i transportu UART.
- `CFG`: liczbę nieudanych transmisji poleceń startowych C4001. Odpowiedź
  `Done` nadal nie jest potwierdzana; tryb wynika z odebranych ramek.

Działają cztery zadania: `TFminiTask`, `C4001Task`, `TowerTask` i `defaultTask`.
`TowerTask` łączy maszynę stanów i sterowanie ruchem; tylko sterownik serw
zapisuje PWM. Kolejki ostatnich próbek i stanu zapewniają spójne odczyty,
a historię orientacji chronią krótkie sekcje krytyczne. Duża mapa nie zajmuje
stosu zadania. Odbiór UART i priorytety przerwań pozostają zachowane.

Nie zastosowano PID ani filtru Kalmana. Wyjście `LASER` pozostaje
nieużywane, z dotychczasowym stanem początkowym niskim.

## Parametry do strojenia

Jedno miejsce konfiguracji to `Core/Inc/system_config.h`.
Operacyjne kąty algorytmu używają przede wszystkim stałych `*_TENTHS`:
10 jednostek oznacza 1°.

| Grupa | Najważniejsze parametry |
| --- | --- |
| Mechanika | `PAN_PWM_*`, `TILT_PWM_*`, `TILT_START_DEG_TENTHS`, `TILT_ENABLE` |
| Ruch | `SCAN_HALF_CYCLE_MS`, `CONTROL_PERIOD_MS`, `PAN_MAX_SPEED_TENTHS_S`, `SEARCH_SPEED_TENTHS_S` |
| Opóźnienia i kąty pomiarów | `SERVO_SETTLE_MS`, `SERVO_LAG_MS`, `LIDAR_TRANSPORT_DELAY_MS`, `ANGLE_UNCERTAINTY_TENTHS` |
| Ważność danych | `LIDAR_MAX_AGE_MS`, `RADAR_MAX_AGE_MS`, `ORIENTATION_MAX_GAP_MS` |
| Weryfikacja | `VERIFY_DURATION_MS`, `VERIFY_MIN_*_SAMPLES`, `VERIFY_STABLE_TOLERANCE_CM`, `VERIFY_MOTION_DELTA_CM`, `VERIFY_RETRIES` |
| Radar i tło | `RADAR_MOTION_MIN_CMS`, `RADAR_MOTION_CONFIRM_SAMPLES`, `BACKGROUND_THRESHOLD_CM`, `BACKGROUND_CONFIRM_PASSES` |
| Lokalizacja i śledzenie | `ACQUIRE_TIMEOUT_MS`, `ACQUIRE_LOCAL_RANGE_TENTHS`, `TARGET_CONFIRM_PASSES`, `TARGET_ASSOCIATION_*`, `TARGET_PREDICTION_HORIZON_MS` |
| Utrata celu | `TRACK_LOST_MS`, `LOST_STAGE_MS`, `LOST_SEARCH_RANGE_*_TENTHS` |

Najpierw skalibruj mechaniczne krańce i opóźnienia, potem mapę i progi ruchu,
a na końcu bramki zgodności celu oraz czasy poszukiwań. Wartości początkowe
nie są wynikiem identyfikacji mechanizmu. Aby pracować bez drugiego serwa,
ustaw `TILT_ENABLE` na 0; kanał CH2 nie zostanie uruchomiony.

## Testy bez sprzętu i na urządzeniu

`tests/test_system.c` sprawdza rzeczywiste moduły C: skanowanie i pauzę,
mapę, klasyfikację, kojarzenie celu, utratę danych i przejścia FSM.
`tests/run_logic_tests.py` kompiluje je ARM GCC i wykonuje kod Thumb
w emulatorze Unicorn. Testy nie emulują serw, UART ani rzeczywistych czujników.

Przykład polecenia używanego w tym workspace, uruchamianego z katalogu projektu:

```powershell
./build/test-python/Scripts/python.exe tests/run_logic_tests.py --gcc 'C:/Users/szymo/AppData/Local/stm32cube/bundles/gnu-tools-for-stm32/14.3.1+st.2/bin/arm-none-eabi-gcc.exe'
```

Środowisko `build/test-python` jest lokalnym, ignorowanym środowiskiem Python
z pakietem `unicorn`. Na innym komputerze użyj Python 3 z tym pakietem
i przekaż własną ścieżkę ARM GCC przez `--gcc`.
Zależność testów jest zapisana w `tests/requirements.txt`, np.:

```powershell
python -m venv build/test-python
./build/test-python/Scripts/python.exe -m pip install -r tests/requirements.txt
```
Przy dostępnym natywnym kompilatorze C można też wykonać testy bez emulatora:

```text
gcc -std=c11 -Wall -Wextra -Werror -ICore/Inc tests/test_system.c Core/Src/scan_motion.c Core/Src/motion_history.c Core/Src/background_map.c Core/Src/object_detection.c Core/Src/target_tracking.c Core/Src/system_fsm.c Core/Src/sensor_protocol.c -o build/test_system
```

Następnie uruchom powstały plik `build/test_system` lub `build/test_system.exe`.
Wariant natywny zwraca liczbę błędów jako kod zakończenia (0 oznacza sukces).
Skrypt/emulacja zgłaszają liczbę przypadków i błędów; wynik dotyczy logiki,
nie stanowi deklaracji testu na mikrokontrolerze.

Na sprzęcie sprawdź kolejno: powtarzalność przejazdów 8 s, zatrzymanie
i płynne wznowienie, uczenie nieruchomego tła, osobę zbliżającą się oraz
idącą poprzecznie, statyczną przeszkodę z innym ruchem w sektorze radaru,
zanik każdego czujnika i utratę śledzonego obiektu. Porównaj rzeczywisty
kąt oraz moment pomiaru z logami i dostrój opóźnienia. Dopiero takie próby
pozwalają ocenić działanie na zadanym dystansie i przy ograniczonej widoczności.

## Zmienione i dodane pliki

Nowe moduły mają nagłówki w `Core/Inc` i implementacje w `Core/Src`:

| Moduł | Przeznaczenie |
| --- | --- |
| `system_config.h` | Wszystkie główne parametry i kalibracja |
| `system_fsm.h/.c` | SCAN, VERIFY, ACQUIRE, TRACK, LOST |
| `background_map.h/.c` | Mapa 181 punktów i potwierdzanie tła |
| `object_detection.h/.c` | Klasyfikacja po nieruchomej obserwacji |
| `target_tracking.h/.c` | Kojarzenie historii i ograniczona predykcja |
| `motion_history.h/.c` | Historia orientacji przypisywana do pomiarów |
| `scan_motion.h/.c` | Wydzielony dotychczasowy skan z pauzą i wznowieniem |

Rozbudowano `tower_control.h/.c`, `pan_servo.h/.c`, `tfmini.h/.c`, `c4001.h/.c`,
`freertos.c` i główny `CMakeLists.txt`. Dodano tę instrukcję i pliki testów:
`tests/test_system.c`, `tests/run_logic_tests.py`, `tests/logic.ld`,
`tests/requirements.txt`. Zaktualizowano opisy etapów 1 i 2.

Nie zmieniano `Sobocik.ioc`, konfiguracji pinów, baudrate, TIM4 ani
priorytetów przerwań. Stos TowerTask zwiększono do 2048 B; mapa i główny
kontekst są statyczne. Przedstawione testy i kompilacja nie zastępują
uruchomienia nowego programu na mikrokontrolerze.
