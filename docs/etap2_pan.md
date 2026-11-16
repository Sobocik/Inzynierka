# Etap 2: PAN sterowany odległością z TFmini

Serwo MG90S jest podłączone do **PB6 / TIM4 CH1**. Masa zasilacza serwa
jest połączona z GND serwa i GND płytki STM32.

## Działanie po uruchomieniu

`PanServoTask` uruchamia PWM z impulsem środkowym 1500 µs. Następnie co 20 ms
pobiera kopię najnowszej próbki TFmini i wyznacza z niej docelowy impuls:

| Poprawny pomiar TFmini | Docelowy impuls PAN |
| --- | --- |
| 20 cm i mniej | 1300 µs |
| 40 cm | 1400 µs |
| 60 cm | 1500 µs |
| 80 cm | 1600 µs |
| 100 cm i więcej | 1700 µs |

Pomiędzy progami obowiązuje zależność liniowa, z zaokrągleniem do 1 µs.
Mapowanie jest ograniczone do MIN/MAX nawet wtedy, gdy poprawna odległość
wykracza poza 20–100 cm. Rzeczywiste kąty wału wymagają kalibracji.

Zmiana impulsu wynosi maksymalnie 5 µs na iterację co 20 ms. Zmiana celu
mniejsza niż 5 µs jest pomijana, aby ograniczyć drobne korekty od szumu.
Pierwsza poprawna próbka po starcie lub utracie danych ustawia cel bez tej
martwej strefy. Punkty końcowe MIN/MAX są zawsze osiągalne.

Do sterowania używana jest wyłącznie próbka, która istnieje, ma ustawioną
ważność i nie jest starsza niż `TFMINI_STALE_MS` (obecnie 300 ms).
Przy niepoprawnej lub nieaktualnej próbce cel zostaje ustawiony na ostatnio
zadany impuls. Program przestaje go zmieniać i utrzymuje to polecenie.
Dotyczy to także sytuacji utraty danych podczas ruchu do wcześniejszego celu.
Bez pierwszej poprawnej próbki utrzymywany jest środek 1500 µs.

Odczyty `0–1 cm / NIEWAZNY` nie sterują serwem. Do próby użyj celu w poprawnym
zakresie czujnika, np. kolejno około 20, 60 i 100 cm przed LiDAR-em.

To mapowanie odległości na położenie głowicy. Obrót LiDAR-u może zmienić
fragment sceny, który jest mierzony; aktualna funkcja nie wyznacza kierunku
obiektu na podstawie samej odległości.

## Konfiguracja

W `Core/Inc/pan_servo.h`:

```c
#define PAN_SERVO_MIN_US             1300U
#define PAN_SERVO_CENTER_US          1500U
#define PAN_SERVO_MAX_US             1700U
#define PAN_SERVO_STEP_US            5U
#define PAN_SERVO_UPDATE_MS          20U
#define PAN_SERVO_DISTANCE_NEAR_CM   20U
#define PAN_SERVO_DISTANCE_FAR_CM    100U
#define PAN_SERVO_TARGET_DEADBAND_US 5U
#define PAN_SERVO_DISTANCE_REVERSED  0
```

Zmień NEAR_CM i FAR_CM, aby dopasować przedział odległości.
`PAN_SERVO_DISTANCE_REVERSED = 1` odwraca zależność: blisko -> MAX_US,
daleko -> MIN_US. STEP_US określa szybkość zmian polecenia, a DEADBAND_US
martwą strefę celu (0 wyłącza ją). CENTER_US to impuls początkowy.

Dawny jednorazowy test startowy został zastąpiony sterowaniem z TFmini.

## Telemetria

Przykładowa końcówka linii:

```text
[PAN] PWM:1475 us Cel:1500 us TF:60 cm TFMINI_RUCH
[PAN] PWM:1500 us Cel:1500 us TF:60 cm TFMINI_HOLD
[PAN] PWM:1500 us Cel:1500 us TF:0 cm BRAK_TFMINI
```

- `PWM`: ostatnia wartość wpisana do rejestru porównania timera.
- `Cel`: impuls wyznaczony z odległości, po uwzględnieniu martwej strefy.
- `TF`: ostatnia odległość odczytana przez zadanie PAN. Może nieznacznie różnić
  się od odległości w części `[LiDAR]`, ponieważ zadania pobierają dane w różnych chwilach.
- `TFMINI_RUCH`: polecenie PWM stopniowo zmienia się w kierunku celu.
- `TFMINI_HOLD`: polecenie PWM osiągnęło cel.
- `BRAK_TFMINI`: brak poprawnej, świeżej próbki; polecenie PWM jest utrzymywane.
- `START`: PWM jeszcze nie zostało uruchomione przez zadanie.

Podawany impuls i status ruchu opisują polecenia, nie pomiar kąta wału.
Sterowanie aktualizuje się co 20 ms; okres telemetrii nadal ustawia
`TELEMETRY_PERIOD_MS` w `freertos.c` (obecnie 1000 ms).

## API dla przyszłych zadań sterowania

```c
#include "pan_servo.h"

bool accepted = PanServo_SetTargetUs(1450); // Wlacza tryb reczny.
bool automatic = PanServo_UseTFmini();     // Powrot do sterowania z TFmini.
```

Nie wywołuj obu funkcji kolejno, jeśli zamierzasz pozostać w trybie ręcznym:
przykład pokazuje dwie osobne możliwości. Kolejka przechowuje ostatnie polecenie.
Cel ręczny poza MIN_US..MAX_US jest odrzucany. Tryb ręczny zachowuje stopniową
zmianę impulsu, a telemetria pokazuje `RECZNY_RUCH` lub `RECZNY_HOLD`.
Pole `TF` w tym trybie pozostaje ostatnim odczytem z pracy automatycznej.

`PanServo_GetState()` udostępnia spójną kopię stanu. Funkcje API są przeznaczone
dla zadań, nie przerwań. Obie kolejki są statyczne, zadanie ma 1024 B stosu.

PWM jest generowane sprzętowo przez TIM4 z częstotliwością 50 Hz i rozdzielczością
1 µs. Kanał TILT pozostaje nieuruchomiony. Tworzenie zadania i kolejek znajduje
się w sekcjach `USER CODE` w `freertos.c`.

## Próba sprzętowa

1. Wgraj firmware i otwórz monitor 115200 8N1.
2. Ustaw przed LiDAR-em cel około 60 cm od czujnika i sprawdź status `OK`.
   Cel PAN powinien wynosić około 1500 µs.
3. Zbliż cel do około 20 cm: cel PAN powinien dążyć do 1300 µs.
4. Oddal cel do około 100 cm: cel PAN powinien dążyć do 1700 µs.
5. Sprawdź ograniczenie na poprawnych odległościach poniżej 20 i powyżej 100 cm.
6. Przerwij transmisję TFmini lub uzyskaj pomiar `NIEWAZNY`. Przy braku transmisji
   po upływie 300 ms powinien pojawić się status `BRAK_TFMINI`, a cel i PWM
   powinny zrównać się na ostatnim zadanym impulsie.
7. Przywróć poprawny pomiar: sterowanie odległością powinno wrócić automatycznie.
