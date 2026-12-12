# Etap 1: czujniki i zadania FreeRTOS

Cel projektu: fuzja TFmini-S i C4001, predykcja ruchu jednego obiektu oraz
sterowanie wspólną głowicą PAN–TILT z dwoma serwami MG90S.

Ten etap opisuje odbiór i przekazywanie pomiarów. Aktualna maszyna stanów
i skanowanie PAN są opisane w `docs/etap2_pan.md`. Fuzja i predykcja
pozostają kolejnymi etapami.

## Co wykonuje każdy wątek

Zadania powstają w `MX_FREERTOS_Init()` w `Core/Src/freertos.c`.

| Zadanie | Priorytet CMSIS | Stos | Praca |
| --- | --- | --- | --- |
| `TFminiTask` | Normal | 2048 B | Czeka na bajty USART1, składa i ocenia ramki LiDAR-u. |
| `C4001Task` | Normal | 2048 B | Konfiguruje radar, czeka na bajty UART4 i parsuje linie. |
| `TowerTask` | Normal | 2048 B | Maszyna SCAN–VERIFY–LOCALIZE–TRACK–LOST i PAN–TILT, aktualizacja co 20 ms. |
| `defaultTask` / `StartDefaultTask` | BelowNormal | 2048 B | Telemetria i LED, harmonogram co 1000 ms. |

Okres wydruków ustawia `TELEMETRY_PERIOD_MS` w `Core/Src/freertos.c`.
Przykładowo 1000 oznacza jeden wydruk na sekundę, a 500 dwa wydruki na sekundę.

Zadania czujników blokują się na kolejce, więc nie odpytują portu w pustej pętli.
Po 100 ms bez bajtów sprawdzają ponownie stan odbioru HAL. Timer sprzętowy
nadal odpowiada za milisekundowy zegar HAL; FreeRTOS ma osobny tick SysTick.

## Przepływ danych

```text
UART -> przerwanie -> kolejka bajtów -> zadanie czujnika -> kolejka ostatniej próbki
                                                        |
                                  telemetria / przyszłe zadanie śledzenia
```

`sensor_callbacks.c` kieruje callback HAL do właściwego odbiornika.
`sensor_uart.c` obsługuje transport wspólny dla obu czujników. W przerwaniu
kopiuje tylko bajt i metadane, ponownie uzbraja odbiór oraz ewentualnie budzi
zadanie. Każdy UART ma osobną statyczną kolejkę 256 elementów.

Każdy bajt zawiera czas odbioru w milisekundach i identyfikator ciągłości
strumienia. Utrata danych lub błąd UART zmienia identyfikator. Zadanie nie
łączy wtedy fragmentu starej ramki z nowymi bajtami. Dodatkowo odrzuca
niekompletną ramkę po zbyt długiej przerwie między bajtami.

`sensor_protocol.c` zawiera parsowanie niezależne od HAL i FreeRTOS:

- TFmini: synchronizacja `59 59`, 9 bajtów, checksum i ocena zakresu/siły sygnału;
- C4001: synchronizacja od `$`, zakończenie `*` i nowa linia, liczba pól,
  sprawdzenie liczb i ich zakresów;
- konwersja metrów na centymetry bez `float`, zaokrąglenie do najbliższej
  liczby całkowitej; połówki od zera, np. `0.715 m -> 72 cm`, `-0.085 m/s -> -9 cm/s`;
- ramka obecności lub braku celu usuwa poprzedni dystans/prędkość radaru.

Wyniki są publikowane przez `xQueueOverwrite()` do kolejek o długości 1.
`TFMini_GetData()` i `C4001_GetData()` pobierają kopię przez `xQueuePeek()`.
Odczyt nie usuwa próbki, więc w przyszłości śledzenie i telemetria mogą
korzystać z tego samego źródła. Są to najnowsze wyniki, a nie historia wszystkich próbek.

## Ustawienia sprzętu

| Zastosowanie | Port | RX STM32 | TX STM32 | Parametry |
| --- | --- | --- | --- | --- |
| TFmini-S | USART1 | PA10 | PA9 | 115200, 8N1 |
| C4001 | UART4 | PC11 | PC10 | 9600, 8N1 |
| Monitor | USART2 | PA3 | PA2 | 115200, 8N1 |

Przerwania USART1 i UART4 mają priorytet NVIC 5. Mogą używać funkcji
FreeRTOS `FromISR`, ponieważ granica w `FreeRTOSConfig.h` również wynosi 5.
Wyższy priorytet zadania i priorytet NVIC są odrębnymi ustawieniami.

Ustawienia priorytetów, prędkości radaru i domyślnego zadania są zapisane
także w `Sobocik.ioc`. Dodatkowe zadania są tworzone w sekcji `USER CODE`,
a własne źródła są wpisane do głównego `CMakeLists.txt`.

## Jak czytać telemetrię

- `OK`: liczba ramek spełniających warunki protokołu, także z nieważnym pomiarem LiDAR-u;
- `BAD`: liczba błędów rozpoznanych przez parser;
- `RX`: liczba bajtów obsłużonych przez callback odbioru;
- `DROP`: liczba bajtów odrzuconych z powodu pełnej kolejki lub błędu przy odbiorze;
- `ERR`: liczba wywołań callbacku błędu UART;
- `REARM`: liczba nieudanych prób uruchomienia odbioru;
- `S`: siła sygnału LiDAR-u;
- `age`: czas od zakończenia odbioru ostatniej zaakceptowanej ramki.

`DROP` nie obejmuje bajtów, które sprzęt utracił przed wywołaniem callbacku.
Czasy są czasami odbioru na STM32, nie dokładnymi czasami pomiaru wewnątrz czujnika.

| Status | Znaczenie |
| --- | --- |
| `BRAK_DANYCH` | Jeszcze nie odebrano poprawnej ramki. |
| `OK` | Świeża ramka i dostępny pomiar. Nie oznacza pewności, że oba czujniki widzą ten sam cel. |
| `NIEWAZNY` | LiDAR przekazał odległość poza 10–1200 cm, zbyt słaby lub nasycony sygnał. |
| `NIEAKTUALNY` | Wiek ostatniej ramki przekracza limit: LiDAR 300 ms, radar 500 ms. |
| `BRAK_OBIEKTU` | Świeża ramka radaru informuje o braku celu. |
| `TYLKO_OBECNOSC` | Radar zgłasza obecność, ale nie dostarcza dystansu/prędkości. |

Limity wieku są początkowe, dobrane do dotychczasowego strumienia. Przy zmianie
częstotliwości raportowania trzeba je dostosować. Jednostki LiDAR-u są nadal
zakładane jako fabryczne centymetry.

Polecenia startowe radaru pozostają `sensorStop`, `setRunApp 1`, `sensorStart`.
Nasłuch działa już podczas konfiguracji. Kod sprawdza wynik transmisji HAL,
ale nie potwierdza odpowiedzi `Done`; odebrany tryb jest widoczny w statusie.
Nie zapisuje konfiguracji radaru do Flash.

## Sprawdzenie na urządzeniu

1. Zbuduj i wgraj firmware standardowym sposobem w IDE, otwórz monitor 115200 8N1.
2. Sprawdź, czy rosną liczniki `OK` obu czujników, a `DROP`, `ERR`, `REARM`
   pozostają na zerze lub nie narastają. `BAD` może pojawić się przy synchronizacji.
3. Dla LiDAR-u ustaw nieruchomy cel w poprawnym zakresie. Sprawdź odległość,
   siłę sygnału i status. Odczyt `2 cm` powinien mieć status `NIEWAZNY`.
4. Przerwij transmisję jednego czujnika. Drugi powinien pracować dalej,
   a odłączony otrzymać status `NIEAKTUALNY`. Przed pierwszą ramką będzie `BRAK_DANYCH`.
5. Przywróć transmisję i sprawdź powrót świeżych danych.
6. Dla radaru sprawdź obecność, brak obiektu i zmianę odległości. Brak dystansu
   lub prędkości jest drukowany jako `---`, zamiast poprzedniej wartości.

Kompilacja nie zastępuje tej próby sprzętowej. Zapasy stosów są początkowe;
po uruchomieniu można je sprawdzić przez `osThreadGetStackSpace()` w debuggerze.

## Kolejny etap

Obsługa PAN na TIM4 CH1/PB6 jest już dodana w etapie 2, opisanym w
`docs/etap2_pan.md`. Pozostaje uruchomienie TILT na CH2/PB7, kalibracja impulsów,
następnie przypisanie orientacji głowicy do próbek oraz zadanie śledzenia.

Przy obracaniu czujników zmiana odległości może wynikać ze zmiany fragmentu
obserwowanej sceny. Sama wspólna oś montażu nie dowodzi zgodności celów radaru
i LiDAR-u. Algorytm fuzji będzie musiał uwzględniać te ograniczenia.
