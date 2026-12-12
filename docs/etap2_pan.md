# Etap 2: maszyna stanów i skanowanie PAN

Ten dokument opisuje wcześniejszy etap samego skanowania. Aktualny program
SCAN–VERIFY–LOCALIZE–TRACK–LOST, konfigurację i testy opisuje
[instrukcja uruchomienia](uruchomienie_systemu.md).

Serwo MG90S jest podłączone do **PB6 / TIM4 CH1**. Masa zasilacza serwa
jest połączona z GND serwa i GND płytki STM32.

## Stan systemu

Domyślnym i obecnie jedynym stanem systemu jest `TOWER_STATE_SCANNING`
(`SKANOWANIE`). Kolejne stany i warunki przejścia dodajemy w
`tower_control.c`, w funkcji `TowerControl_Update()`.

Skanowanie ma trzy fazy ruchu:

1. `TOWER_SCAN_POSITIONING_START`: dojazd ze środka do początku zakresu.
2. `TOWER_SCAN_FORWARD`: przejazd 0° -> 180° w 8 sekund.
3. `TOWER_SCAN_BACKWARD`: przejazd 180° -> 0° w 8 sekund.

Po powrocie do 0° natychmiast rozpoczyna się kolejny przejazd do 180°.
Pełny cykl trwa **16 sekund**, bez dodatkowych pauz na krańcach.
Fazy ruchu należą do stanu SKANOWANIE.

TFmini i C4001 nadal odbierają pomiary i publikują je do telemetrii.
Skanowanie jest niezależne od ich odczytów oraz statusów.
Testowe sterowanie odległością zostało zastąpione maszyną stanów.
Logika wykrywania i śledzenia obiektu nie jest jeszcze dodana.

## Uruchomienie i przebieg ruchu

PWM zaczyna od impulsu środkowego 1500 µs. Następnie polecenie stopniowo
przechodzi do 500 µs. Przy obecnej kalibracji ten dojazd trwa około 4 s.
Od osiągnięcia początku zakresu liczymy pierwszy przejazd 8 s.

| Czas od rozpoczęcia przejazdu od 0° | Impuls | Nominalny kąt zadany | Kierunek |
| --- | --- | --- | --- |
| 0 s | 500 µs | 0° | do 180° |
| 2 s | 1000 µs | 45° | do 180° |
| 4 s | 1500 µs | 90° | do 180° |
| 6 s | 2000 µs | 135° | do 180° |
| 8 s | 2500 µs | 180° | nawrót do 0° |
| 12 s | 1500 µs | 90° | do 0° |
| 16 s | 500 µs | 0° | kolejny przejazd do 180° |

Położenie zadane wynika z upływu czasu `HAL_GetTick()`, a nie z liczby
wykonań pętli. Chwilowe opóźnienie zadania nie wydłuża kolejnych cykli.
Kod uwzględnia zawinięcie 32-bitowego licznika czasu.
Aktualizacja polecenia następuje co 20 ms; przy obecnych impulsach
odpowiada to zwykle zmianie o 5 µs na aktualizację.

500–2500 µs pozostaje wstępnie przyjętym zakresem dla nominalnych 180°,
opisanym w [karcie MG90S firmy Shenzhen Sky Star](https://www.tinytronics.nl/product_files/000263_Data_Sheet_of_MG90S_Analog_Servo_Motor.pdf).
Rzeczywiste kąty wymagają kalibracji konkretnego egzemplarza.
STM32 nie odczytuje położenia wału. Również dojazd początkowy opisuje
przebieg polecenia, a nie potwierdzone mechanicznie osiągnięcie 0°.
Jeżeli serwo na krańcu dobija do ogranicznika lub stale buczy,
przerwij próbę i zawęź MIN_US/MAX_US.

## Podział kodu i zadań

| Element | Odpowiedzialność |
| --- | --- |
| `tower_control.c` | Maszyna stanów, fazy skanowania, obliczanie ruchu w czasie i publikacja stanu. |
| `pan_servo.c` | Uruchomienie PWM, kontrola zakresu impulsów i wpisywanie polecenia do TIM4 CH1. |
| `freertos.c` | Tworzenie zadań i kolejek oraz wysyłanie telemetrii. |

`TowerTask` wykonuje `TowerControl_Task(&htim4)`, ma priorytet Normal
i stos 1024 B. To jedyny właściciel wyjścia PAN. Zastępuje wcześniejsze
`PanServoTask`. Zadania aplikacji to: `TFminiTask`, `C4001Task`,
`TowerTask` i `defaultTask`.

Stan jest publikowany przez statyczną kolejkę długości 1.
`TowerControl_GetState()` pobiera spójną kopię przez `xQueuePeek()`.
Telemetria nie zmienia ruchu. PWM jest generowane sprzętowo z częstotliwością
50 Hz i rozdzielczością 1 µs. Kanał TILT pozostaje nieuruchomiony.
Tworzenie zadania i kolejki znajduje się w sekcjach `USER CODE` w `freertos.c`.

## Konfiguracja

Czas i okres sterowania w `Core/Inc/tower_control.h`:

```c
#define TOWER_CONTROL_UPDATE_MS 20U
#define TOWER_SCAN_SWEEP_MS     8000U
```

Kalibracja zakresu w `Core/Inc/pan_servo.h`:

```c
#define PAN_SERVO_MIN_US        500U
#define PAN_SERVO_CENTER_US     1500U
#define PAN_SERVO_MAX_US        2500U
```

Zmiana MIN_US/MAX_US nie zmienia czasu jednego przejazdu: nadal wynosi
`TOWER_SCAN_SWEEP_MS`. Impuls środkowy musi mieścić się pomiędzy nimi.

## Telemetria

Przykładowa końcówka linii:

```text
[SYS] Stan:SKANOWANIE | [PAN] PWM:1000 us Cel:500 us Kat_zad:45.0 deg DOJAZD_DO_0
[SYS] Stan:SKANOWANIE | [PAN] PWM:1500 us Cel:2500 us Kat_zad:90.0 deg 0->180
[SYS] Stan:SKANOWANIE | [PAN] PWM:2500 us Cel:500 us Kat_zad:180.0 deg 180->0
```

- `PWM`: ostatnia wartość wpisana do rejestru porównania timera;
  preload stosuje ją od następnego okresu PWM.
- `Cel`: koniec bieżącego kierunku ruchu; na krańcu zmienia się na przeciwny.
- `Kat_zad`: nominalny kąt z impulsu, nie zmierzony kąt wału.
- `DOJAZD_DO_0`: początkowy dojazd do początku zakresu.
- `0->180` / `180->0`: kierunek bieżącego przejazdu.
- `Stan:START`: zadanie nie opublikowało jeszcze uruchomionego PWM.

Okres wydruków ustawia `TELEMETRY_PERIOD_MS` w `freertos.c` (1000 ms).
Nie jest on okresem aktualizacji serwa.

## Próba sprzętowa

1. Wgraj firmware i otwórz monitor 115200 8N1.
2. Poczekaj na zakończenie `DOJAZD_DO_0` — około 4 s przy obecnych impulsach.
3. Zmierz czas od jednego krańca do drugiego: powinien wynosić około 8 s.
   Pełny powrót do tego samego krańca powinien trwać około 16 s.
4. Sprawdź powtarzanie nawrotów przez kilka cykli i rzeczywisty zakres kątowy.
5. Zmieniaj odległość przed czujnikiem. Skanowanie powinno przebiegać nadal
   w tym samym rytmie, niezależnie od statusów czujników.
