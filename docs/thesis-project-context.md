# Praca Inżynierska - Kontekst Projektu

## Informacje ogólne

- **Autor:** Wiktor, Automatyka i Robotyka, 7. semestr, Politechnika Wrocławska
- **Rok akademicki:** 2026/2027
- **Rodzaj pracy:** Eksperymentalna (praca inżynierska)
- **Tytuł PL:** Porównanie uczenia ze wzmocnieniem i polityki dyfuzyjnej w generowaniu trajektorii manipulatora
- **Tytuł EN:** Comparison of Reinforcement Learning and Diffusion Policy in Manipulator Trajectory Generation

---

## Cel pracy

Systematyczne porównanie dwóch podejść do generowania trajektorii manipulatora:
- **Reinforcement Learning:** SAC (Soft Actor-Critic) i PPO (Proximal Policy Optimization)
- **Diffusion Policy:** trening per-task od zera na własnym zbiorze demonstracji (Chi et al., 2023)

Zadanie: **Pick & Place** w trzech wariantach trudności:
1. **L1 - Stała scena:** pozycja obiektu i celu stała
2. **L2 - Randomizacja:** losowa pozycja obiektu w workspace
3. **L3 - Perturbacje:** L2 + dynamiczne zakłócenia w trakcie ruchu

Kryteria porównawcze: skuteczność wykonania zadania (kryterium główne), precyzja odłożenia obiektu, efektywność i jakość ruchu, odporność na wzrost trudności, koszt uzyskania polityki (dane i czas uczenia). Miary: sekcja „Ewaluacja i eksperymenty - ustalenia".

---

## Stack technologiczny

| Komponent | Technologia |
|---|---|
| Symulacja | Gazebo Harmonic (Gz Sim 8) - headless (`gz sim -s`) |
| Framework robotyczny | ROS 2 Jazzy (Ubuntu 24.04) |
| Manipulator | Franka FR3 (wcześniej planowana Panda/FER, zmieniono na FR3) |
| Sterowanie | ros2_control + gz_ros2_control |
| RL | stable-baselines3 (SAC, PPO) |
| Diffusion Policy | PyTorch + diffusers |
| Tracking | Weights & Biases |
| Konteneryzacja | Docker + Docker Compose |
| GPU | RTX 4060 (PC), zintegrowana grafika (laptop) |

---

## Harmonogram (10 tygodni + okres wakacyjny)

| Tygodnie | Kamień milowy |
|---|---|
| 1-2 | Przegląd literatury + konfiguracja środowiska - **zamknięte** |
| 3-4 | Implementacja środowiska symulacyjnego (scena P&P, węzły ROS 2, 3 poziomy trudności) - **zamknięte** (otwarta tylko faza 2 krokowania, `multi_step`) |
| 5-6 | Implementacja i trening SAC oraz PPO ← **in progress** - SAC **L1 zamknięty** (04.10.2026, ewaluacja deterministyczna 50/50); SAC **L2 98/100** (13.10.2026, wariant `_wp`); `train_ppo.py` napisany (12.10.2026), nietrenowany |
| 7-8 | Zbiór demonstracji + trening Diffusion Policy - zbiory z 07/09.09 **nieaktualne**; nowe L1 i L2 z 08.10.2026; DP **L1 49/50** (28.10.2026, epoka 2000, deterministyczny seed scen 1000 jak SAC, 95% CI 0.895-0.996, latencja 62 ms/zapytanie ≈ 7.8 ms/krok); L2 do treningu |
| 9-10 | Eksperymenty porównawcze + pisanie pracy |

---

## Ustalenia projektowe - obserwacje, akcje, sterowanie (research 07.2026)

### Przestrzeń obserwacji (wspólna dla SAC, PPO i DP)

Wariant **state-based** (oracle state z Gazebo), wektor ~20-30 wymiarów:

| Składnik | Wymiar | Uwagi |
|---|---|---|
| Pozycja końcówki (EE) | 3 | w bazie robota |
| Orientacja EE | 4 lub 6 | kwaternion albo reprezentacja 6D (Zhou 2019) - spójnie u obu metod |
| Rozwarcie chwytaka | 1 | |
| Pozycja obiektu (kostka) | 3 | rozważyć **względnie**: wektor EE→obiekt (jak panda-gym) |
| Pozycja celu | 3 | rozważyć względnie: wektor obiekt→cel |
| (opcjonalnie) kąty stawów | 7 | |
| (opcjonalnie) prędkości stawów | 7 | |

- Normalizacja wszystkiego do [-1, 1] per wymiar - jedna konwencja w obu pipeline'ach (DP: statystyki datasetu; SB3: `VecNormalize` lub ręcznie).
- DP przyjmuje historię obserwacji ($T_o = 2$), SAC/PPO pojedynczy stan - przy pełnym stanie markowskim nie psuje porównania, odnotować w pracy.
- Wariant vision-based jawnie odrzucony (koszt obliczeniowy, poza harmonogramem) → future work.

### Przestrzeń akcji (wspólna dla SAC, PPO, DP i skryptowanego eksperta)

**4D delta-EE, orientacja zamrożona (chwytak pionowo w dół):**

```
a = (delta_x, delta_y, delta_z, g) ∈ [-1, 1]⁴
```

- Skalowanie: nominalnie `ACTION_SCALE` = **5 cm na oś na krok** przy `dt` = 50 ms (20 Hz).
  **Faktyczny ruch EE to 1-3 cm/krok** (zmierzone 10.2026), bo wąskim gardłem jest limit
  prędkości stawów (`MAX_JOINT_VEL` = 1.0 rad/s → `|delta_q| ≤ 0.05` rad/krok, patrz „Tor sterowania"),
  a nie `ACTION_SCALE`. Pełna akcja jednej osi daje (kinematycznie, jeden krok):

  | Poza | ±x | ±y | ±z | przekątna XYZ (zadane 8.7) |
  |---|---|---|---|---|
  | `Q_READY` | 1.6 | 2.7 | 1.6 | 1.7 |
  | nad kostką L1 | 1.4-1.6 | 2.7 | 1.3-1.5 | 1.1 |
  | połowa transportu | 2.0-2.2 | 2.7-2.8 | 1.5-1.6 | 1.3 |
  | nad celem lewym | 3.8-4.3 | **0.5-0.8** | 1.1-1.5 | 0.6 |

  W symulacji transport idzie ~2.2 cm/krok (staw ~0.04 rad/krok), zgodnie z tabelą. Skutek dla
  polityki: powyżej |a| ≈ 0.3-0.5 akcja w praktyce wybiera tylko kierunek, długość kroku ustala
  limit stawów. Ruch w `y` nad celem jest ~5x wolniejszy niż w `x` - to poza, w której joint1
  prawie się nie obraca (patrz „Tor sterowania", poza nad celem). W pracy opisywać jako
  **ograniczenie prędkości stawów**, nie przestrzeni akcji. Wcześniejszy zapis „max 5 cm/krok
  (≈ 1 m/s EE)" był prawdziwy tylko przed wprowadzeniem `limit_joint_step`.
- Chwytak `g`: ciągłe wyjście sieci, interpretacja **binarna z progiem** (wzór: FurnitureBench), żeby polityka nie trzepotała chwytakiem.
- Uzasadnienie delta-EE: task space = akcje w przestrzeni zadania, wyższa efektywność próbkowa (Matas 2018, Martín-Martín 2019, Zhu 2020); position control > velocity control dla DP (Chi 2023).
- **Opcja zapasowa: delta joint position (7D)** - zero IK, brak problemu osobliwości; literatura pokazuje że bywa lepsza (Effective Tuning Strategies, arXiv:2410.01220 - delta-EE często narusza ograniczenia IK).

### Tor sterowania

```
Polityka (delta_EE @ 10-20 Hz)
  → clip akcji + clip do workspace box (x∈[-0.15,0.7], y∈[-0.6,0.6], z∈[0.42,0.65])
  → IK: damped least-squares na jakobianie (pinocchio), q̇ = Jᵀ(JJᵀ+λ²I)⁻¹·err
  → clip do limitów stawów z marginesem CLIP_MARGIN = 0.05 rad
  → limit_joint_step: cały krok stawów skalowany tak, by max |delta_q| ≤ MAX_JOINT_VEL·dt = 0.05 rad
  → joint_trajectory_controller (jednopunktowa trajektoria, time_from_start ≈ dt)
  → gz_ros2_control (interfejs pozycyjny) → Gazebo
  → obserwacje wracają do polityki
```

- IK: własna implementacja DLS (deterministyczne, testowalne, bez węzłów MoveIt w pętli treningu).
- **Jakobian 6x7 (decyzja skorygowana 08.2026)**:
 Błąd 6D = `[p_des − p_cur ; log3(R_des · R_curᵀ)]`,
  człon obrotowy z osobną wagą `w_rot`. Frame IK: `fr3_hand_tcp` (punkt między palcami),
  jakobian w `pin.ReferenceFrame.LOCAL_WORLD_ALIGNED`.
- **Kinematyka: pinocchio** Praca opisuje metodę DLS, nie wyprowadzenie kinematyki FR3.
  Uwaga implementacyjna: model budowany z URDF **po** `strip_finger_mimic`, zawiera link `world` + fixed joint, więc `model.nq` = 9 (7 ramienia + 2 palce) - indeksowanie przez
  `model.getJointId(name)`.
- **Fakty o modelu pinocchio** zbudowanym z naszego URDF (po `strip_finger_mimic`)

  | Fakt | Wartość | Konsekwencja |
  |---|---|---|
  | `model.nq` | **9** (7 ramienia + 2 palce) | `world` + fixed joint nie wnoszą DOF; indeksuj przez `model.getJointId(name)`, nigdy pozycyjnie |
  | Frame IK | `fr3_hand_tcp` (id 29 z 54) | **nie** `fr3_link8` |
  | Jakobian z `computeFrameJacobian` | **6x9** | kolumny palców trzeba odciąć przed DLS - powód **wymiarowy**, nie numeryczny (`dq` wyszłoby 9-elementowe). Wcześniejszy zapis „inaczej `JJᵀ` jest osobliwe" **sprostowany**: kolumny palców mają normę `0.0`, więc `JJᵀ` się nie zmienia - wartości singularne `6x9` i `6x7` identyczne. Szczegóły: `docs/constants-derivations.md` §7 |
  | `fr3_joint4` limity | `[-3.077, -0.117]` | `q4 = 0` jest **poza** zakresem - test osobliwości łokcia rób na `-0.117` |
  | FK w pozie ready | `p = [0.307, 0.0, 0.487]`, oś Z TCP = `[0,0,-1]` | poza ready już ma chwytak pionowo w dół → `R_des` bierz wprost z `FK(q_ready).rotation` |

  Pinocchio 4.0.0 wchodzi do obrazu jako zależność tranzytywna `ros-jazzy-moveit`, nie jest
  instalowane jawnie - sourcowanie `/opt/ros/jazzy/setup.bash` wystarcza, by go zaimportować.
- Porażka IK (osobliwość/limit stawu) = no-op + ewentualna mała kara; **logować częstość**
  (ciekawa statystyka porównawcza DP vs RL) - licznik `ik_failures` w `info` wrappera.
- JTC zamiast forward_position_controller - interpolacja między komendami = gładszy ruch, istotne przy metryce smoothness.
- **Zasada uczciwości porównania:** identyczny action space, identyczny kontroler i konfiguracja dla RL, DP **i eksperta zbierającego demonstracje** (ekspert nagrywa sekwencje (obs, delta_EE, g) wykonywane tym samym torem - NIE surowe plany MoveIt).
- **`limit_joint_step` + `MAX_JOINT_VEL = 1.0` rad/s zostają (decyzja 08.10.2026).** Wprowadzone
  jako naprawa ucieczki `joint2` do limitu (pomiar 13.09: przy 1.0 rad/s przestrzelenie 0.000,
  od ~2 rad/s ucieczka do twardego ogranicznika i blokada, patrz „Znane problemy" pkt 1).
  Skalowanie całego kroku, a nie przycinanie per staw, zachowuje kierunek wyliczony przez IK.
  Od wdrożenia **zero blokad** w ~700k kroków treningu (runy `_curriculum_v2` i
  `sac_L1_seed0_20261004_1256`). Koszt: ruch EE 2-3x wolniejszy (tabela w „Przestrzeń akcji"),
  dłuższe epizody w krokach; na wyuczalność wpływu nie widać (SAC L1 = 100%). Podniesienie
  limitu do realnych limitów FR3 (~2-2.6 rad/s) **odpada** - to dokładnie strefa ucieczki.
  Zmiana w tej chwili unieważniłaby SAC L1 i nowe demonstracje (wspólny tor sterowania).
  W pracy: świadome ograniczenie prędkości stawów, wspólne dla SAC, eksperta i DP; ~40% limitu
  FR3 to typowy zapas bezpieczeństwa.
- **Strażnik `dq_max = 1.0` w `solve_ik` działa tylko dla małych kroków.** Pojedyncze
  wywołanie na dystans ~0.6 m (start curriculum z `Q_READY` nad cel) zwraca `reason: "no-op"`
  w **iteracji 0** dla 200/200 próbek - pierwszy krok DLS przekracza 1 rad. Duże skoki robi
  `_solve_ik_path` w `gym_env`: łańcuch rozwiązań co `ACTION_SCALE`, każde z poprzedniego `q`
  (200/200 L, 100/100 P, błąd TCP ≤ 0.98 mm). Odrzucone: `dq_max=np.inf` - też zbiega, ale na
  **inną gałąź przestrzeni zerowej** (różnica do 0.34 rad na stawie przy tej samej pozie TCP),
  czyli start w konfiguracji, do której polityka sama nigdy nie dojedzie.
- **Poza nad celem bocznym jest skręcona (zaobserwowane 10.2026).** Przy marszu DLS z `Q_READY`
  nad cel lewy `joint1` kończy na ok. **−0.2 rad** (kierunek do celu: +1.57), sięgnięcie w bok
  robią `joint3` (~+1.18), `joint5` i `joint7`. Przyczyna: zamrożona orientacja - obrót `joint1`
  o 90° obraca chwytak wokół pionu, co musiałby skompensować `joint7`, a DLS wybiera najmniejszą
  zmianę stawów w każdym kroku. Kinematycznie poprawne i z zapasem: zejście do blatu (z = 0.425)
  bez porażek IK, min. zapas do limitu 0.83 rad, ogniwa nad blatami. Dla toru L2 (9 pozycji
  kostki x 2 cele, pełna sekwencja) 18/18 bez porażek IK, min. zapas 0.54 rad. Znane
  ograniczenie DLS z zamrożoną orientacją, do opisania w pracy; konsekwencja to wolny ruch w `y`
  nad celem.

### Chwytak - ostrzeżenia praktyczne (decyzja podjęta)

1. Mimic joints w gz_ros2_control/DART **niewspierane** (potwierdzone) - `fr3_finger_joint2` nie podąża za `fr3_finger_joint1`.
2. **`DetachableJoint` przetestowany i odrzucony jako niekompatybilny z `gz_ros2_control`
   (gz-sim 8.11.0, ROS Jazzy vendor).** Mechanizm sam w sobie działa poprawnie
   (zweryfikowane na izolowanym minimalnym świecie: default-attach, `detach`,
   re-`attach` via topic - wszystko 1:1 zgodne z oczekiwaniami). Problem: gdy
   `parent_link` znajduje się na łańcuchu stawów aktuowanych przez
   `gz_ros2_control` (position command interface), rzeczywisty ruch ramienia NIE
   jest respektowany przez sztywne ograniczenie `DetachableJoint` - przyczepiony
   obiekt nie podąża za ruchem (zweryfikowane na `fr3_link1` i `fr3_link7`;
   działa tylko przy sztywnym teleportowaniu całego modelu, co nie ma zastosowania
   przy realnym sterowaniu). Wniosek: `gz_ros2_control`'s pozycyjne komendy
   najpewniej nie przechodzą przez pełny solver dynamiki zgodny z dodatkowymi
   (closed-loop) ograniczeniami.
3. **Ostateczna decyzja: Opcja A** - jawne sterowanie oboma palcami
   (`fr3_finger_joint2` jako pełnoprawny `command_interface`/`state_interface` w
   `ros2_control`, dopisany do `fr3_gripper_controller` w `controllers.yaml`).
   Wymagało dodatkowo usunięcia znacznika URDF `<mimic>` z `fr3_finger_joint2`
   (hardkodowany w `franka_hand.xacro`, brak parametru do wyłączenia) -
   `ros2_control` odmawia `command_interface` na mimic joint. Rozwiązane przez
   post-processing wygenerowanego URDF w `bringup.launch.py`
   (`strip_finger_mimic`, `xml.etree.ElementTree`) zamiast patchowania
   `franka_description`.
4. **Baza przytwierdzona do świata** (`<link name="world"/>` + fixed joint
   `world_to_base` w `fr3_gazebo.urdf.xacro`, xyz 0 0 0). Bez tego model jest
   w Gazebo free-floating i siły reakcji przy chwycie kostki przewracają całego
   robota (zaobserwowane przy pierwszych próbach chwytu z
   `rqt_joint_trajectory_controller`). Odpowiada realnemu FR3 przykręconemu do
   stanowiska; zero wpływu na action space i przestrzeń obserwacji.
5. **Fizyka chwytu - strojenie NIEPOTRZEBNE (rozstrzygnięte 07.09.2026).** Chwyt
   i podniesienie kostki zweryfikowane najpierw ręcznie
   (`rqt_joint_trajectory_controller`), a następnie ruchem z polityki: skryptowany
   ekspert zebrał 100/100 udanych demo na L2 przy `drop_rate` 0.000, na domyślnym
   tarciu palców i `mu=1.0` kostki. To był właśnie odkładany test poślizgu -
   statyczne podniesienie go nie zastępowało, ruch 5 cm/krok tak. Poniższe
   ustalenia zostają jako opis mechanizmu i punkt wyjścia, gdyby `drop_rate`
   podniósł się przy RL albo DP (polityka może szarpać inaczej niż automat faz):
   - **DART ignoruje `<contact><ode>`** - `kp`, `kd`, `min_depth` w
     `fr3_world.sdf` to parametry ODE, silnik (`gz-physics-dartsim`) ich nie
     czyta. Z całej sekcji `<surface>` działa wyłącznie
     `<friction><ode><mu>/<mu2>`. Nie tracić czasu na kręcenie tymi gałkami.
   - **Tarcie liczy się z pary kontaktowej**, nie z jednego kształtu. Kostka ma
     `mu=1.0`, ale palce (`fr3_leftfinger` / `fr3_rightfinger` z
     `franka_description`) nie mają zdefiniowanego tarcia - biorą domyślne.
     Podbicie samej kostki daje ograniczony efekt. Docelowo bloki
     `<gazebo reference="fr3_leftfinger">` z `<mu1>`/`<mu2>` w naszym
     `fr3_gazebo.urdf.xacro` - **nie** patchujemy `franka_description` (ta sama
     zasada co przy `strip_finger_mimic`). Nazwy linków potwierdzić w
     wygenerowanym URDF przed implementacją.
   - **Drugi lever obok tarcia: siła normalna.** Siła tarcia = `mu` x siła
     normalna, a ta przy sterowaniu pozycyjnym bierze się z „przesterowania"
     komendy palców (kostka 5 cm → palec nominalnie 0.025 m; komenda niższa =
     docisk). Do rozstrzygnięcia razem z progiem binarnym `g` w action space -
     jaką konkretnie wartość zamknięcia wysyła polityka.
   - Przy finalnym strojeniu **odnotować w pracy**, czy użyte `mu` jest
     fizycznie uzasadnione (okładziny palców FR3 na plastiku), czy potraktowane
     jako czysty parametr symulacji.

### Wznawianie treningu - `--resume` (09.09.2026)

`train_sac.py` co `--save-freq` kroków nadpisuje **jeden** punkt wznowienia w katalogu przebiegu:
`latest.zip` + `latest_replay_buffer.pkl`. Osobno od historycznych checkpointów, bo:

- **Sam model nie wznawia SAC-a.** Bez bufora uczeń rusza z pustym zbiorem off-policy, czyli
  formalnie „wznowiony" przebieg wyrzuca całą zebraną wiedzę o środowisku. Bufor musi lecieć razem.
- **Bufor waży ~150 MB** przy `buffer_size=1e6`, więc zapis jednej kopii per checkpoint kosztowałby
  gigabajty na przebieg. Stąd stała nazwa i nadpisywanie: to punkt przetrwania awarii, nie historia.
- **`--timesteps` jest CELEM, nie budżetem wywołania.** SB3 przy `reset_num_timesteps=False`
  **dodaje** `total_timesteps` do licznika, więc naiwne przekazanie celu przy wznowieniu przestrzeliwuje
  o wszystko, co już przetrenowane (zmierzone: wznowienie z 1200 na „1800" doszło do 3000).
  `remaining_timesteps()` odejmuje; wznowienie do już osiągniętej liczby kończy się komunikatem,
  nie kolejnym przebiegiem.
- **`monitor.csv` nie jest dopisywany, tylko nadpisywany** przez `Monitor`, więc każde wznowienie
  dostaje własny plik `resumeN.monitor.csv`. `load_results()` globuje `*monitor.csv` i widzi komplet.
- **Rozgałęzienie eksperymentu z cudzych wag = nowy katalog, nie `--resume` w starym (09.2026).**
  `--resume` czyta i zapisuje w tym samym katalogu, więc pierwszy punkt wznowienia nadpisałby
  `latest.zip`/bufor źródłowego runu, a nowe monitory skleiłyby się ze starymi w jedną krzywą.
  Praktyka: nowy katalog z samym `latest.zip` skopiowanym ze źródła → `--resume` na nowy
  katalog startuje z pustym buforem (brak pliku bufora = pusty bufor), cała reszta zapisuje się
  osobno. Flaga `--no-buffer` była na chwilę dodana i usunięta - ten sam efekt bez kodu.
  Uwaga: przy wznowieniu z pustym buforem i licznikiem 900k warunek `learning_starts=1000` jest
  dawno spełniony, więc gradient leci od pierwszego kroku na buforze z kilkoma przejściami.
- **Checkpointy wag: `--checkpoint-freq` (domyślnie 20000), niezależnie od celu (10.2026).**
  Wcześniej `save_freq = timesteps // 5` liczyło się od **celu**, więc run `_curriculum_v2`
  (cel 1M, budżet 100k) nie zapisał **żadnego** checkpointu i nie dało się ewaluować faz, w których
  polityka odkładała. Checkpoint to same wagi (~3 MB, `save_replay_buffer=False`), punkt
  wznowienia to wagi + bufor. Licznik `CheckpointCallback` startuje od zera w każdym procesie,
  więc po wznowieniu siatka się przesuwa (np. 280k → 310k); nazwy plików mają łączny licznik.

### Zapis konfiguracji runu i przechowywanie wyników (13.10.2026)

- **`run_config.json` w katalogu runu** - `train_sac` i `train_ppo` dopisują przy każdym starcie
  (także `--resume`) wpis z flagami, `argv`, licznikiem kroków na starcie, hostem, wersjami
  bibliotek i **hashami plików `franka_rl` i `franka_task`** (od 29.10.2026 - środowisko i nagroda siedzą w `franka_task`; klucze to gołe nazwy plików, więc nowe wpisy porównują się ze starymi). Wcześniej wariant nagrody było widać tylko po nazwie
  runu, a wersji kodu nie dało się odtworzyć wcale. Wznowienie dopisuje kolejny wpis zamiast
  nadpisywać, bo run przerwany i wznowiony na innym kodzie to w praktyce dwa różne eksperymenty.
- **Hashe blobów zamiast hasha commita** - kontener nie widzi `.git` (montowane są tylko `src`,
  `data`, `evaluation`). Liczone są tak samo jak `git hash-object`, z kopii w `install/`, czyli
  z kodu, który faktycznie się wykonuje. Obejmują więc też niezacommitowane zmiany. Commit z daną
  wersją pliku znajduje `git log --all --find-object=<hash>`. Odrzucone: montowanie `.git`
  (wymaga odtworzenia kontenera, a `git status` widziałby `/ws` jako repo bez `docs/` i `docker/`).
  Runy sprzed 13.10.2026 (w tym SAC L1 `20261004_1256`) tego pliku nie mają.
- **Przechowywanie: prywatne repo modeli na Hugging Face Hub** (`tools/push_run_to_hub.py`,
  uruchamiany na hoście przez `uv`). Układ ścieżek w repo HF odpowiada temu repozytorium, więc
  pobranie odtwarza `data/runs/<run>` i `evaluation/<...>` na miejscu. Replay buffer (~1-2 GB na
  run, łącznie ~2 GB z ~2.6 GB w `data/`) nigdy nie jest wysyłany - służy tylko do `--resume` na
  maszynie, która trenowała. Checkpointy (~500 MB łącznie) tylko na żądanie. Odrzucone: Git LFS
  (limity darmowego planu i ciężkie repo kodu), GitHub Releases (dobre do zamrożonych wyników,
  niewygodne do bieżącej synchronizacji).

### Reward i RL - ustalenia

- Sparse reward dla czystego SAC/PPO nierozwiązywalny w budżecie → **shaped reward** dla obu algorytmów: kara odległości EE-obiekt + bonus za chwyt + kara odległości obiekt-cel + bonus sukcesu + mała kara ‖a‖².
- **PBRS (Ng i in. 1999) odrzucone na rzecz gęstego kosztu stanu (09.2026).** Trzy niezależne
  przyczyny: (1) przy γ < 1 stanie w miejscu płaci `F(s,s) = −(1−γ)Φ(s) > 0`, tym więcej, im
  dalej od celu - artefakt większy niż użyteczny sygnał; (2) gwarancja wymaga `Φ(terminal)=0`, więc
  wcześniejsze zakończenie wypłacało nagromadzone kształtowanie (łata `R_DROP`); (3) skok za chwyt
  przez wyłączenie członu sięgania wynosił ~0.0007. Ostatni run z PBRS
  (`sac_L1_seed0_20260914_1419`, 178k kroków): **zero chwytów**. Pełny opis: notatki autora
  (`Notes/Wnioski z przebiegu treningu SAC L1.md`).
- **Obecna nagroda: koszt stanu (`_state_cost` w `gym_env`).**
  `r = C(s') + R_GRASP·[pierwszy chwyt] + R_SUCCESS·[sukces] − W_ENERGY·‖a‖²`,
  `C = −W_TRANSPORT·d_transport − [¬grasped ∧ ¬nad_stołem_celu]·(W_REACH·d_reach + W_G·(1−progress)) + W_RELEASE·[na celu ∧ ¬grasped ∧ chwytak otwarty]`.
  `progress` = średnia łańcucha 4 etapów chwytu (XY → Z → palce w oknie → uniesienie), każdy
  mnożony przez poprzedni, więc kolejności nie da się obejść. Upuszczenie nie kończy epizodu
  (`R_DROP` nieużywane). `W_RELEASE` = 0.05 to premia za stan, więc farmienie ograniczone przez
  `W_RELEASE/(1−γ)` = 5 ≪ `R_SUCCESS` = 20.
- **Klif zwolnienia - główna przyczyna, dla której SAC nie odkładał (diagnoza 09.2026).**
  Człon sięgania wracał zawsze, gdy kostka nie była trzymana i nie leżała w tolerancji celu
  (5 cm). Zmierzone w buforze (150k przejść): trzymanie kostki nad celem −0.14/krok, kostka
  spadająca −0.31/krok, kostka **leżąca na stole celu 6 cm od środka −0.79/krok**. Otwarcie
  opłacało się więc tylko przy P(sukces) > ~0.66, a empirycznie było ~0.4 (jitter startu ±7.5 cm
  na oś vs tolerancja 5 cm) - **wiszenie z kostką było racjonalną strategią**, nie błędem
  uczenia. Ten sam klif karał już samo opuszczanie kostki na blat poza tolerancją (gaśnie
  `is_grasped` poniżej 0.435), stąd wiszenie ~10 cm nad celem. Naprawa: człon sięgania nie wraca,
  dopóki środek kostki jest w rzucie stołu celu: `|delta_x|, |delta_y| < GOAL_TABLE_BOUND = 0.125` [W]
  (kwadrat, nie koło - stół jest prostopadłościanem; `z` nie jest sprawdzane, bo stół to pełna
  bryła od podłogi, więc środek kostki w jego rzucie nie może być poniżej blatu). Po zmianie
  kostka obok celu kosztuje **−0.09/krok** (zmierzone w buforze), czyli tyle co trzymanie.
  Odrzucone: dodatkowa premia za „kostkę nad stołem" - żeby zrównoważyć −0.65/krok, musiałaby
  dać 0.65/(1−γ) = 65 > `R_SUCCESS` (farmienie), a objęcie nią trzymanej kostki nagradzałoby
  właśnie wiszenie. Koszt: odłożona obok celu kostka nie daje już sygnału do ponownego chwytu
  poza `d_transport` (świadomie zaakceptowane).
- **Pesymizm krytyka wobec rzadkiej akcji (run `sac_L1_seed0_20260921_1331`, 900k kroków bez
  curriculum).** Chwyt opanowany (912/1012 epizodów), sukces ~5.5% w monitorze, **0/50 w
  ewaluacji deterministycznej**. Tylko **55 z 900k** przejść miało otwarte palce nad celem; sonda
  krytyka w stanach „kostka trzymana nad celem": `Q(wymuszone otwarcie) ≈ −29` vs
  `Q(polityka) ≈ −7`, akcja chwytaka w polityce deterministycznej ~−0.6 (nigdy nie otwiera).
  Pułapka off-policy: akcja rzadka w buforze → zaniżone Q → aktor jej nie wybiera → bufor się nie
  zapełnia. Więcej kroków tego nie naprawi. **TQC odrzucone** - dokłada pesymizmu, a problemem
  jest niedoszacowanie, nie przeszacowanie.
- **Reverse curriculum (Florensa i in. 2017) - mieszany rozkład stanów startowych w jednym runie
  (09-10.2026).** Z prawdopodobieństwem `--curriculum-rate` epizod startuje z kostką w chwytaku
  nad celem (`_start_holding_cube`: `_solve_ik_path` → `_go_to` z palcami w `GRASP_OPENING_MAX` →
  teleport kostki w osiągnięty TCP → zamknięcie → potwierdzenie chwytu przez `N_GRASP_CONFIRM+1`
  kroków symulacji); poza tym start standardowy. Nieudany start → zwykły start, a flagi chwytu
  wracają do stanu sprzed próby. `_just_grasped` nie odpala (`_ever_grasped` ustawione przed
  potwierdzeniem), więc `R_GRASP` nie jest wypłacane za darmo. Parametry: `CURRICULUM_HEIGHT` =
  (0.05, 0.2) m nad celem, `CURRICULUM_XY_JITTER` = 0.075 m. Flaga `curriculum_start` w `info`
  i `monitor.csv`.
  - **Nie osobna faza treningu**, bo faza „tylko odkładanie" + faza „całe zadanie" to ryzyko
    katastrofalnego zapominania i brak łączenia umiejętności.
  - **Wpływ na porównanie z DP:** brak trajektorii eksperta (to nie imitacja), rozkład ewaluacji
    bez zmian (`curriculum_rate = 0`). W metodzie pracy trzy zdania: co, z jakim
    prawdopodobieństwem, że ewaluacja startuje standardowo. Run 1331 = ablacja „bez curriculum".
  - **Analiza:** `is_grasped` (zatrzask) i `min_cube_to_goal` w epizodach curriculum są z
    definicji zawyżone - wskaźniki pełnego zadania liczyć **tylko z `curriculum_start == False`**.
  - **Pierwsza próba nieudana (`_curriculum_v2`, wagi 900k, rate 0.5, nagroda jeszcze z klifem):**
    odkładanie z curriculum działało do ~30k kroków (otwarcia nad celem 25%), potem zanik do 0%
    i wywożenie kostki poza stół. Po poprawce klifu ten sam start z wag 900k: sukces w monitorze
    rósł, ale **0/50 deterministycznie** - polityka oscylowała (otwarcia w porcjach po 10k
    kroków: 16→3→1→18→3→5→15→0.4%), a odziedziczony aktor dalej zamykał.
  - **Run od zera z curriculum - SUKCES (`sac_L1_seed0_20261004_1256`, rate 0.2, 600k kroków).**
    Odkładanie z curriculum działało od początku (27-67% sukcesów w epizodach curriculum przy
    ~0% chwytów w pełnym zadaniu do 230k). Chwyt pojawił się ~280-320k, a sukces pełnego zadania
    skoczył **z 0% do 91% w ~60k kroków** i trzymał się 91-96% do końca. **Ewaluacja
    deterministyczna checkpointu 600k: 50/50 (95% CI 93-100%), 69 kroków na epizod.**
    Interpretacja (do wyników pracy): agent nauczył się odkładania, zanim umiał chwytać, więc
    chwyt tylko połączył gotowe fragmenty - dokładnie mechanizm reverse curriculum. Run 900k
    nauczył się chwytu, nie widząc ani jednego udanego odłożenia, i utknął w wiszeniu.
  - **Zachowanie nauczonej polityki:** sonda checkpointu 430k - nisko nad celem polityka
    podnosi kostkę i nie puszcza, otwiera dopiero z ~10 cm. **Zrzuca kostkę zamiast ją
    odstawiać** (sukces wymaga tylko spoczynku w tolerancji). Ekspert (i DP) odstawia - różnica
    stylu do opisania, ryzykowne na prawdziwym robocie.
- Kara ‖a‖² w nagrodzie RL: tak (standard, cytat panda-gym/Fetch). **Żadnych filtrów dolnoprzepustowych na akcjach** u żadnej metody - smoothness raportowana z surowych trajektorii.
- SAC+HER możliwy jako eksperyment dodatkowy (tylko off-policy; SB3 `HerReplayBuffer`). PPO nie wspiera HER.
- Oczekiwanie: SAC 5-10x efektywniejszy próbkowo niż PPO; PPO może nie zdążyć na L2/L3 - to też jest wynik (metryka efektywności próbkowej).
- **PPO (`train_ppo.py`, 12.10.2026, na prośbę promotora).** Ten sam env, nagroda (z opcją
  `--transport-waypoint`), curriculum i układ runu co SAC, nazwa `ppo_<poziom>_seed<n>_<data>`.
  Wynik negatywny (nie wyuczył się w budżecie) jest akceptowalny i raportowany jako efektywność
  próbkowa. Różnice wynikające z on-policy:
  - Hiperparametry: domyślne SB3/rl-zoo dla ciągłego sterowania z jednym env [P] - `n_steps` 2048
    (~10 epizodów na aktualizację), `batch_size` 64, `n_epochs` 10, `gae_lambda` 0.95, `clip` 0.2,
    `ent_coef` 0, lr 3e-4. Jedno Gazebo, więc jeden env - bez równoległych środowisk, które są
    zwykłym atutem PPO.
  - Normalizacja nagrody (`VecNormalize`, `norm_obs=False`) - zwroty rzędu −100…−300 psułyby
    regresję głowy wartości. Obserwacje są już w [−1, 1], więc ewaluacja nie potrzebuje statystyk.
  - Punkt wznowienia = model + `latest_vecnormalize.pkl` (nie ma bufora); przerwany rollout
    przepada.
  - Aktualizacja gradientu idzie między rolloutami, a Gazebo biegnie w tym czasie dalej (faza 1,
    free-run) i ramię trzyma ostatnią komendę. Raz na rollout daje to jeden długi krok, widoczny w
    `sim_dt_max`. Jeśli okaże się szkodliwy: pauza świata na czas aktualizacji (callback
    `_on_rollout_end` + serwis `/world/fr3_world/control`, którego jeszcze nie mostkujemy).
  - Ewaluacja: `evaluate_rl` rozpoznaje algorytm po nazwie runu (`--algo` nadpisuje).
- ~~Curriculum: trening L2 startujący z wag L1~~ - **zmienione (10.2026):** L2 trenowane
  **od zera tym samym przepisem co L1** (ta sama nagroda, `--curriculum-rate 0.2`, checkpointy co
  20k), żeby w pracy stało „jedna metoda rozwiązuje oba poziomy". Polityka L1 to w praktyce jedna
  trajektoria, więc zysk z transferu niepewny; transfer ewentualnie jako osobny eksperyment.
  Budżet: cel 1.5M (~10 h przy ~43 krokach/s), kryterium przerwania ustalone z góry.
  **Uwaga:** `config.CURRICULUM_RATE` = 0.5 (domyślna wartość flagi), a raportowany run L1 użył
  jawnie 0.2. Run bazowy bez curriculum wymaga jawnego `--curriculum-rate 0`.
- **Pierwszy run L2 (`sac_L2_seed0_20261010_1318`, 1.06M kroków, padł na blokadzie `joint2`
  przy `reset()`) - polityka umie jeden stół naraz (diagnoza 12.10.2026).** Ewaluacja
  deterministyczna z podziałem na strony, po 30 epizodów: checkpoint 650k - lewy **0/14**, prawy
  **14/16**; checkpoint 1030k - lewy **11/13**, prawy **1/17**. Sukces w monitorze rósł do ~58%
  (600-700k), potem spadł do ~21%; w tym samym czasie `critic_loss` z ~4 do 20-30, `ent_coef` z
  0.02 do 0.095, akcje prawie stale w nasyceniu (±0.97-0.99). Przegrywająca strona za każdym
  razem wygląda podobnie: EE jedzie w ścianę `WORKSPACE_BOX` (`y = ±0.6`) i tam stoi. Przy 650k
  nie puszcza kostki, przy 1030k puszcza ją w ruchu, kostka sunie po blacie i staje ~9 cm od celu
  (8/17 epizodów w tym samym punkcie ~(0.08, −0.58)). Wspólna przyczyna po stronie nagrody:
  `d_transport` to prosta 3D do celu na wysokości blatu, więc kostka jedzie ze spodem 1-1.5 cm
  nad blatem (środek ~0.435-0.44), a każde podniesienie jest karane. W 2/17 epizodów kostka
  zaklinowała się o wewnętrzną krawędź prawego stołu (`y ≈ −0.378`, `z ≈ 0.42`). Ekspert tego nie
  robi, bo przenosi na `HOVER_Z = 0.55`.
- **Wariant nagrody: transport przez punkt nad celem (`--transport-waypoint`, 12.10.2026).**
  Dopóki środek kostki nie jest w rzucie stołu celu (`GOAL_TABLE_BOUND`), `d_transport` to długość
  drogi przez punkt `TRANSPORT_CLEARANCE = 0.08` m [P] nad celem:
  `‖kostka − (cel + h·ẑ)‖ + h`. Nad stołem jest to zwykła prosta do celu. Droga nigdy nie jest
  krótsza od prostej i najwyżej o `2h` dłuższa, więc ograniczenie kosztu stanu się nie zmienia.
  Na granicy stołu koszt skacze o ≤ `h`. Ten skok jest w porządku, bo kostka przekraczająca granicę
  nisko i tak musiała przejść przez droższe stany przed nią. Domyślnie wyłączony, żeby run L1
  `20261004_1256` pozostał odtwarzalny. Runy z wariantem mają w nazwie sufiks `_wp`, a `--resume`
  odmawia startu bez tej samej flagi. **Konsekwencja dla pracy:** jeśli L2 z wariantem zadziała,
  „jeden przepis na oba poziomy" wymaga powtórzenia L1 z tą flagą albo jawnego opisu różnicy.
  Strona celu (`goal_side`) jest od teraz w `info`, `monitor.csv` i `evaluate_rl` (osobne
  podsumowania `goal_left` / `goal_right` poza L1).
- **SAC L2 z wariantem rozwiązany (`sac_L2_seed0_20261012_1406_wp`, 13.10.2026).** Od zera,
  `--curriculum-rate 0.2 --transport-waypoint`, 1.5M kroków (dwa wznowienia, bez awarii `joint2`).
  Ewaluacja deterministyczna, 100 epizodów: **98/100** (95% CI 0.930-0.994), lewy **50/51**, prawy
  **48/49**, `drop_rate` 0.000. Porażki: jedna bez chwytu (lewy, EE stoi 0.83 m od celu), jedna
  z kostką 5.6 cm od celu (prawy, dwie próby zwolnienia). W odróżnieniu od runu `20261010_1318`
  obie strony uczą się razem: w monitorze lewa rusza ~500k, prawa ~700k, od ~1.1M obie ~95%;
  `critic_loss` na końcu ~2.4 (bez wzrostu do 20-30), `ent_coef` ~0.037. Wariant nagrody był więc
  tym, czego brakowało. **Otwarte:** L1 do powtórzenia z `--transport-waypoint` (patrz wyżej).
  `run_config.json` w tym runie nie ma (wszystkie starty sprzed tej funkcji).

### Diffusion Policy - ustalenia

- Wariant **CNN (U-Net 1D + FiLM)**, nie Transformer (łatwiejszy tuning wg autorów).
- Trening: DDPM ~100 kroków; inferencja: **DDIM ~10 kroków** (inaczej nie zmieści się w częstotliwości sterowania). Latencja inferencji DP vs MLP = dodatkowa metryka.
- Chunking: T_o = 2, T_p = 16, T_a = 8 (wartości z papieru, do ablacji).
- **Korekta terminologii w pracy:** oryginalny DP trenowany per-task od zera na 50-200 demonstracjach - nie "finetuning pretrenowanego modelu" (to domena VLA typu Octo/π₀). U nas: trening od zera na własnym datasecie.
- Demonstracje: **scripted expert** - automat 8 faz (approach → descend → close → lift → transport
  → place → release → settle) emitujący akcje 4D w tej samej przestrzeni co SAC i DP, przepuszczane
  przez ten sam `env.step()`. **Nie** waypointy przez MoveIt (wcześniejszy zapis „sekwencja
  waypointów przez IK / MoveIt" sprostowany 09.2026) - demonstracja spoza przestrzeni akcji polityki
  jest niereprodukowalna, więc bezużyteczna jako cel imitacji. Cel: 100-200 udanych demo na L2 -
  **pierwsze 100 zebrane 07.09.2026** (`data/demos/demo_L2_seed0_20260907_1445/`, 100/100 prób,
  ~8 min). Dosypanie drugiej setki innym seedem jest tanie i daje materiał na ablację „rozmiar
  zbioru vs jakość DP".
  Uwaga: scripted expert = demonstracje unimodalne → osłabia atut multimodalności DP, uczciwie
  przedyskutować (→ Mandlekar 2021).
  Format zbioru: `ep_XXXX.npz` per epizod (`obs` T+1, `action` T, `reward` T, `goal_pos`) +
  `meta.json` z normalizacją i układem obserwacji - bez tego pliku zbiór jest za pół roku
  nieczytelny, bo `REL_SCALE`/`WORKSPACE_BOX` mogą się zmienić. Zapisywane są wyłącznie epizody
  udane; `episodes.jsonl` i `summary.json` trzymają wszystkie próby, żeby `success_rate` eksperta
  pozostał mierzalny.
- **Zbiory z 07.09 i 09.09.2026 są NIEAKTUALNE (10.2026).** Zebrane przed `limit_joint_step`
  i zmianami resetu - akcje z nich wykonane w obecnym `step()` nie odtworzą tych trajektorii, a
  zasada uczciwości wymaga jednego toru dla eksperta, SAC i DP. Zostają na dysku jako historia,
  **nie trenować na nich DP**. Nowe zbiory: L1 i L2.
- **Budżety faz eksperta przeliczone (08.10.2026).** Stare budżety zakładały ruch 5 cm/krok;
  po `limit_joint_step` ekspert padał w `TRANSPORT` 13/13 na L1 (44 kroki przy budżecie 40),
  na L2 także w `APPROACH` (do 33 przy 30). Pomiar na 16 losowych epizodach L2 z luźnymi
  budżetami: 16/16 sukcesów, max faz `APPROACH` 33, `DESCEND` 13, `LIFT` 12, `TRANSPORT` 55,
  `PLACE` 11, najdłuższy epizod 129 kroków. Nowe budżety ~1.35x max: `APPROACH` 45, `DESCEND` 18,
  `LIFT` 18, `TRANSPORT` 75, `PLACE` 16 (suma 192 < 200, asercja w `collect_demos` przechodzi).
- **Ekspert jest wolniejszy od SAC:** ~105 kroków na L1 wobec 69 u SAC. SAC nie wznosi się do
  `HOVER_Z` = 0.55 i zrzuca kostkę z ~10 cm. DP będzie naśladował wolniejszego eksperta - przy
  porównaniu długości epizodu i ścieżki to efekt źródła danych, nie metody.
- **Na L1 zbiór to praktycznie jedna trajektoria.** Ekspert jest w pełni deterministyczny, a scena
  L1 stała, więc 100 demo różni się tylko szumem fizyki. DP nie zobaczy stanów obok tej
  trajektorii (przesunięcie rozkładu przy rolloucie). Jeśli rollouty DP na L1 będą się rozjeżdżać:
  wstrzykiwanie szumu do akcji **wykonywanych** przy zapisie **czystej** akcji eksperta
  (Laskey i in. 2017). Na zapas nie dodawane.
- **DP L2 - pierwsza ewaluacja słaba, diagnoza (03.11.2026).** `dp_L2_seed0_20261103_0906`
  (2000 epok na `demo_L2_seed0_20261008_1040`), seed scen 1000, 50 epizodów: `latest.pt`
  **23/50** (CI 0.33-0.60), chwyt 98%, drop 0. Porażki mają jeden wzór: kostka ląduje na stole
  4-8 cm od celu (`SUCCESS_XY_TOL` = 5 cm), DP jej nie puszcza, podnosi i odkłada obok.
  Dwie przyczyny:
  1. **Przeuczenie.** Val loss ma minimum ~epoki 1000 (0.0042) i rośnie do 0.0068 przy 2000,
     train spada dalej (na L1 val = train, bo scena stała). `checkpoints/epoch_1000.pt`:
     **38/50** (CI 0.63-0.86) - przedziały rozłączne. Epokę wskazał val loss, nie rollouty na
     seedzie 1000; checkpointów **nie** wybierać po wyniku na seedzie testowym (wynik zawyżony).
  2. **Brak stanów korygujących w danych.** Ekspert puszcza kostkę dopiero przy błędzie < 1 cm
     (`PLACE` jedzie wprost w `goal - cube`): błąd XY w chwili puszczenia mediana 0.4 mm, max
     4.6 mm; stanów „kostka w chwytaku przy blacie, > 2 cm od celu" jest **0/121**. DP nauczył się,
     że sygnałem do puszczenia jest `cube_to_goal ≈ 0`; postawienie obok to stan spoza rozkładu.
- **Demonstracje korygujące (04.11.2026) - odpowiedź na pkt 2.** Zwykły szum na akcjach
  (DART, Laskey 2017) tu nie wystarcza: ekspert P przy 20 Hz kasuje 1 cm szumu w następnym
  kroku, więc stan „5 cm obok, przy blacie" i tak nie powstaje; poza tym DP uczy się ciągów
  16 akcji, a zaszumione wykonanie + czyste etykiety rozbija ich spójność. Zamiast tego **celowy
  błąd**: w części epizodów (`--place-error-rate`) `PLACE` stawia kostkę na `goal + offset`
  (promień 3-6 cm, kierunek losowy, osobny strumień RNG `PLACE_ERROR_RNG_STREAM` - sceny bez
  zmian), potem poprawka `LIFT_OFF` (pionowo o `CORRECTION_LIFT` 3 cm - przesuwanie kostki
  dotykającej stołu ciągnęłoby ją po blacie) → `SHIFT` → `LOWER` → `RELEASE`. Akcje celujące w
  zły punkt mają `label_valid = False` w `ep_XXXX.npz`; `DemonstrationDataset` odrzuca okna, w
  których taka akcja jest **od bieżącego kroku w przód**. Akcje z przeszłości w oknie mogą być
  zamaskowane - zostały naprawdę wykonane, a ich odrzucenie wycinałoby pierwszy krok poprawki.
  Stare zbiory bez maski = wszystko ważne. Limit epizodu przy zbieraniu rośnie o
  `CORRECTION_BUDGET` (30), żeby asercja budżetów faz dalej działała. Próba na L2, 20/20 z
  błędem: sukces 1.000, poprawka średnio 10.2 kroku, najdłuższy epizod 142 (< 200 z ewaluacji),
  90% akcji ważnych. Dla porównania metod to zmiana **tylko zbioru DP** - ekspert, `step()`,
  przestrzeń akcji i tolerancje bez zmian; w pracy jako augmentacja + ablacja czyste vs korygujące.
- **Pakiet `franka_diffusion` (08.10.2026):** osobny pakiet `ament_python`, nie podkatalog
  `franka_rl`. Trening (dataset, model, DDPM) bez ROS - czyta tylko `data/demos/`. Jedynie
  `eval.py` importuje środowisko (rollout), więc zależność idzie w jedną stronę - od 29.10.2026
  `franka_diffusion → franka_task` (`exec_depend`), wcześniej `→ franka_rl`. `torch`/`diffusers`
  celowo poza `package.xml` (PyPI w Dockerfile, `rosdep` szukałby w apt). Ewaluacja DP używa
  `run_episode(env, act)` i `summarize()` z `franka_task/evaluation.py` - ta sama procedura
  co dla SAC/PPO.
- **DP jest state-based - FiLM nie wiąże się z kamerą.** FiLM to warunkowanie dowolnym wektorem
  (`h' = γ(c)·h + β(c)` per kanał). U Chi i in. U-Net 1D odszumia sekwencję akcji, a obserwacja
  (+ embedding kroku dyfuzji) warunkuje każdy blok przez FiLM; wariant wizyjny różni się tylko
  enkoderem obrazu, a praca raportuje też wyniki „low-dim" (stan). U nas warunek = wektor 17D
  z `observations.py` z `T_o` kroków, spłaszczony - **ta sama obserwacja co SAC**, więc różnica
  wyników wynika z metody, nie z wejścia. Napisać to wprost, bo DP kojarzy się z wizją.
- **Multimodalność - plan opcjonalny, po rdzeniu (10.2026).** Ekspert losuje jedną z **dwóch**
  tras transportu **niezależnie od obserwacji** (rzut monetą na start) - inaczej p(a|o) jest
  unimodalne i każdy model nauczy się reguły. W wolnej przestrzeni średnia dwóch tras jest zwykle
  wykonalna, więc sukces DP i BC może wyjść równy: mierzyć **rozkład trajektorii** (np. histogram
  maks. wysokości / strony objazdu), DP = dwa skupienia, BC = jedno pośrodku. Porównanie
  **DP vs BC-MLP** (ta sama obserwacja, regresja MSE), nie DP vs SAC - SAC nie imituje, więc nie
  uśrednia trybów. Tryb zapisywany w `ep_XXXX.npz`/`meta.json`; zbiór unimodalny zostaje jako
  ablacja; ~200 demo przy dwóch trybach.
- **Odrzucone: L1 + przeszkoda zamiast perturbacji w L3 (10.2026).** Przewaga DP przy
  przeszkodzie to multimodalność, która dotyczy uczenia z demonstracji, nie RL (SAC wybierze
  jedną trasę). Koszt: nagroda `−d_transport` ciągnie w przeszkodę (lokalne minimum, tygodnie
  strojenia), DLS-IK nie omija przeszkód ogniwami, kontakty w DART to ryzyko blokad. Dobór
  zadania pod jedną metodę osłabia porównanie - L3 (perturbacje, gdzie może wygrać RL) zostaje
  jako przeciwwaga dla scenariuszy sprzyjających DP. Perturbacje są tanie: `set_cube_pose` w
  trakcie epizodu.

### Poziom L3 - perturbacje (decyzje 19-26.10.2026)

- **Wzorzec: eksperymenty odporności z Push-T w Chi et al. (2023)** - człowiek przesuwa obiekt w
  trakcie wykonania, polityka musi przeplanować. Wzorzec z pracy o DP jest celowy: test nie jest
  ustawiony pod RL. Odpowiednik u nas to teleport kostki przez `set_cube_pose`. Odrzucono
  przeciwnika przykładającego siły w stylu RARL (Pinto et al., 2017): to metoda treningu
  odporności RL, a nie neutralny test porównawczy, a siły w Gazebo wymagałyby wrench pluginu.
  Teleport jest tańszy i powtarzalny co do seeda.
- **Typy perturbacji: `displace` i `goal_switch` (oba zrobione, 26.10.2026).** `displace`
  przesuwa kostkę o 5-15 cm, zanim zostanie chwycona. `goal_switch` zamienia stół celu na
  przeciwny w trakcie transportu - bez fizyki i bez losowania (strumień RNG nietknięty). Trzeci kandydat, wybicie kostki z chwytaka, **odłożony**: teleport kostki
  ściśniętej w palcach grozi niestabilnością kontaktu w DART, a ekspert musiałby umieć ponowić
  chwyt z LIFT/TRANSPORT. Jedno zdarzenie na epizod.
- **Wyzwalanie stanem sceny, nie numerem kroku.** Metody poruszają się z różną prędkością, więc
  stały krok trafiałby u jednej w podejście, a u drugiej w transport. `displace` odpala, gdy
  kostka nie jest chwycona, a odległość EE-kostka w 3D mieści się w `CUBE_START_JITTER_TRIGGER`
  (8-12 cm). Przy zawisie eksperta 12.5 cm nad kostką wypada to na początku schodzenia.
  **Wyzwalacz jest uzbrajany dopiero, gdy EE był dalej niż 12 cm** - EE w `Q_READY` stoi w
  (0.307, 0, 0.487), czyli ~11 cm od kostki w (0.4, 0), więc bez tego część epizodów miała
  perturbację w kroku 0, co jest inną pozycją startową, a nie zakłóceniem w ruchu.
  **Otwarte:** po uzbrojeniu został 1/40 epizod z `perturb_step = 1` (kostka tuż za pasmem,
  pierwszy krok APPROACH wprowadza EE w pasmo). Jeśli perturbacja ma zawsze trafiać tuż przed
  chwyt, dodać warunek „EE prawie nad kostką w XY".
- **`goal_switch` odpala, gdy chwycona kostka jest bliżej niż `GOAL_SWITCH_XY_DIST` = 0.45 m
  od celu w XY.** Odległość start-cel w XY to 0.515-0.94 m (rogi strefy L2), więc próg nigdy nie
  jest przekroczony na starcie, a na bezpośredniej trasie punkt 0.45 m od celu (~(0.31, ±0.20))
  leży jeszcze nad stołem głównym: polityka zdecydowała się na stronę, ale nie dojechała do
  szczeliny. Koszt zawrócenia ~0.8 m. Uzbrajanie jak przy `displace`: chwyt dalej niż próg, bo
  start z curriculum trzyma kostkę nad stołem celu i zamieniałby cel w kroku 0. W chwili
  zamiany zerowane jest `_min_cube_to_goal` (metryka odnosi się do celu końcowego), `goal_side`
  w `info` pokazuje cel końcowy. **Rozważony wariant: zamiana po wyjściu kostki za obrys stołu
  głównego** (później, ~0.29 m przed celem, czytelny warunek geometryczny). Odrzucony na rzecz
  stałego progu, bo moment przekroczenia obrysu zależy od trasy (0.24-0.35 m od celu przy
  ścinaniu narożnika), a koszt powrotu wychodzi prawie ten sam (~0.86 vs ~0.83 m).
- **Nowa pozycja kostki: losowanie z odrzucaniem w pudełku o zmierzonym zasięgu.** Przesunięcie
  wokół startu L2 bez ograniczeń daje x ∈ [0.25, 0.75] - kostka zostaje na stole, ale robot
  nie sięga. Siatka IK co 5 cm (DLS, zamrożona orientacja, łańcuch z `Q_READY`, 20.10.2026):
  chwyt (z = 0.425) zawodzi od x = 0.70 przy |y| > 0.20 i wszędzie przy x = 0.75, zawis
  (z = 0.55) od x = 0.60 przy |y| ≥ 0.30, a x = 0.70 jest nieosiągalne w całości (do tego
  `WORKSPACE_BOX` przycina EE do x ≤ 0.70). Epizod z nieosiągalną kostką mierzy geometrię, nie
  odporność. Stąd `CUBE_START_XY_BOX` = [0.25, 0.60] x [−0.25, 0.25] (osiągalne na obu
  wysokościach) i warunki odrzucenia: przesunięcie w `CUBE_START_XY_JITTER` oraz odstęp od XY
  chwytaka > `CUBE_START_EE_CLEARANCE` = 0.07 (palec 4 cm od osi + pół kostki + zapas - bez tego
  kostka mogłaby wylądować pod palcami albo w nie wejść). Najgorsza zmierzona akceptacja: 4.6%
  (kostka w rogu L2, chwytak od środka), więc `CUBE_START_MAX_TRIES = 1000`; przy 100 wyjątek
  leciałby w ~1% takich epizodów. Wyczerpanie prób rzuca wyjątkiem - `None` dałby po cichu
  epizod L3 bez perturbacji. Sampler jest czystą funkcją w `perturbations.py` (test na wielu
  seedach bez Gazebo).
- **Osobny strumień losowy perturbacji (`[seed, PERTURB_RNG_STREAM]`).** Odrzucanie zużywa
  zmienną liczbę losowań; na wspólnym `np_random` rozjechałyby się kolejne sceny. Z osobnym
  strumieniem epizod i na L3 ma tę samą kostkę i cel co na L2 dla tego samego seeda -
  **porównanie L2 → L3 jest sparowane**. Generator tworzony tylko przy podanym seedzie, jak
  `np_random` w Gymnasium.
- **Walidacja: L3 wymaga typu perturbacji, L1/L2 go zabraniają.** L3 bez perturbacji to L2 pod
  złą etykietą. Jedna funkcja (`FrankaPickPlaceEnv._check_perturbation`) w środowisku i we
  wszystkich skryptach, przed utworzeniem katalogu runu.
- **Protokół: główny wynik zero-shot** - polityki trenowane na L2 (SAC `_wp`, DP z demo L2)
  ewaluowane na L3. Odporność czytana tylko z epizodów, w których perturbacja zaszła (grupa
  `perturbed` w `summary.json`); odsetek epizodów bez perturbacji raportowany osobno, żeby
  polityka, która nie podjeżdża do kostki, nie zawyżała wyniku. Trening na L3 (SAC, DP na demo
  z perturbacjami) - drugi etap.
- **Ekspert musiał nauczyć się przeplanowania (26.10.2026).** Pierwszy przebieg L3 `displace`
  (`demo_L3_displace_seed0_20261026_1544`): **17/40**, wszystkie 23 porażki w DESCEND i w każdej
  `length − perturb_step = 17`, czyli równo budżet fazy (18). DESCEND celował w przesuniętą
  kostkę po skosie i nie zdążał. Dla DP to podwójnie złe: zapisywane są tylko sukcesy, więc
  zbiór miałby prawie same małe przesunięcia i zero przykładów ponownego podejścia. Poprawka:
  błąd XY > `REPLAN_XY_TOL` = 3 cm w DESCEND → powrót do APPROACH z wyzerowanym budżetem
  (APPROACH kończy się w 1 cm, więc próg nie odpala przy zwykłym chwycie). Po poprawce na tych
  samych seedach (`demo_L3_displace_seed0_20261026_1551`): **40/40**, `replan_rate` 0.975.
- **To samo przy `goal_switch`: budżet TRANSPORT (26.10.2026).** TRANSPORT jedzie za celem z
  obserwacji, więc skręca sam; ekspert wykrywa zmianę celu (skok > 5 cm), zeruje licznik fazy, a
  z PLACE wraca do TRANSPORT (nie opuszcza kostki ku staremu celowi). Pierwszy przebieg
  (`demo_L3_goal_switch_seed0_20261026_2009`): **37/40**, trzy porażki w TRANSPORT, każda
  `length − perturb_step = 76` - budżet 75 nie mieści drogi powrotnej (~0.8 m obok podstawy
  robota, dłuższej niż najdłuższy zwykły transport). Ogólne podniesienie budżetu złamałoby
  asercję `collect_demos` (suma budżetów < 200 na L1/L2), więc dłuższy budżet
  (`SWITCH_TRANSPORT_BUDGET` = 120) dostaje tylko transport po zamianie. Po poprawce
  (`demo_L3_goal_switch_seed0_20261026_2012`): **40/40**, `replan_rate` 1.0, zamiana w krokach
  49-92.
- **Horyzont 200 kroków wystarcza dla `displace`:** epizody eksperta 115 średnio, p90 126,
  max 142. Na L2 limit nie był aktywny (SAC max 124, ekspert 139), więc L2 przy dłuższym
  limicie dałby te same wyniki.
- **Limit 300 kroków tylko dla `goal_switch`.** Ekspert: średnio 142, p90 162, max 171 -
  zmieściłby się w 200 z zapasem 29 kroków. 300 zostaje jako zapas dla polityk wolniejszych od
  eksperta (SAC na L2 był szybszy od eksperta, DP nie zmierzony); wartość do ewentualnego
  zmniejszenia po pierwszych ewaluacjach. Limit nie wpływa na zachowanie polityk trenowanych przy
  200 (czasu nie ma w obserwacji). L1/L2/`displace` zostają przy 200, więc ich wyniki są
  porównywalne z wcześniejszymi.
- **Zero-shot SAC L2 → L3 (26.10.2026).** `sac_L2_seed0_20261012_1406_wp`, deterministycznie,
  seed 1000 (te same sceny co ewaluacja L2: 98/100, porażki IK 0.013 na krok):

  | Wariant | Sukces | Porażki IK na krok | Katalog w `evaluation/` |
  |---|---|---|---|
  | `displace` | **96/100** (lewy 51/51, prawy 45/49) | 0.000 | `..._displace_cr0_seed1000_20261026_2027` |
  | `goal_switch`, cel końcowy prawy (start lewy) | **46/47** | 0.000 | `..._goal_switch_cr0_seed1000_20261026_2031` |
  | `goal_switch`, cel końcowy lewy (start prawy) | **12/53** | **0.651** | jw. |

  `goal_switch` łącznie 58/100; perturbacja zaszła w 94/100 epizodów (6 bez niej - chwyt lub
  zrzut przed progiem). **`displace` polityka znosi prawie bez straty** - widzi pozycję kostki
  w każdym kroku i po prostu za nią jedzie. **`goal_switch` przegrywa w jedną stronę.**
- **Mechanizm porażki prawy → lewy: limit `joint2` za podstawą + zakleszczenie (26.10.2026,
  diagnoza na żywym Gazebo, 3 epizody, ten sam przebieg w każdym).** Po zamianie celu SAC tnie
  najkrótszą drogą w XY i wjeżdża EE prawie nad podstawę robota - 5-8 cm od osi `joint1`, za
  nią i w lewo (`x ≈ −0.05, y ≈ +0.05, z ≈ 0.52-0.54`) - naciskając przy tym w dół (`a_z ≈ −1`).
  Taki stan nie występował w L2 (poza rozkładem treningowym). Żeby zejść tam z chwytakiem
  pionowo w dół, bark musi odchylić się do tyłu: rozwiązanie IK z zakleszczonej pozy wymaga
  `joint2 = −1.839` - **poza fizycznym limitem** (±1.836), a tym bardziej poza zakresem z
  `CLIP_MARGIN` (−1.786); nawet z `Q_READY` ten sam punkt wymaga `joint2 = −1.778`, 8 mrad od
  granicy. **To skraj przestrzeni roboczej, nie osobliwość**: najmniejsza wartość singularna
  jakobianu w tej pozie to 0.22, tyle co w pozie ready (0.2211). Promieniowy test zasięgu z
  `Q_READY` potwierdza strefę: w kierunku 135° (za podstawą, po lewej) IK zawodzi od r = 0.30 m
  przy z = 0.45 i od r = 0.20 m przy z = 0.65; w pozostałych badanych kierunkach (0°, ±45°,
  ±90°) dochodzi do osi. IK kończy się `max_iters`, `step()` trzyma ramię w miejscu, stan się
  nie zmienia, a deterministyczna polityka powtarza tę samą akcję - **stan pochłaniający**
  (w jednym epizodzie 226 kolejnych porażek IK, do limitu 300 kroków). Asymetria lewo/prawo
  pochodzi z polityki, nie z robota: w drugą stronę SAC wybiera trasę omijającą strefę.
  Ekspert tam nie wjeżdża (jego trasa jest ≥ 0.36 m od osi), więc demo L3 są czyste.
- **Decyzja: wynik zostaje, środowisko bez zmian (26.10.2026).** Porażka jest prawdziwa -
  polityka sama kieruje ramię w niewykonalny cel - i niesie treść do pracy: SAC uogólnia się
  na perturbację obserwowaną wprost (`displace`), a nie na zmianę zadania, której trasy nie
  widział (`goal_switch`). `ik_failure_rate` w podsumowaniu ewaluacji odróżnia ten tryb porażki
  od „chybił celu" i trzeba go raportować obok sukcesu. Odrzucone:
  - *strefa zakazana wokół osi podstawy* (cylinder ~0.2 m, rzutowanie `p_des` na brzeg, jak
    `WORKSPACE_BOX`) - nie dotyka żadnej sensownej trasy, ale to zmiana środowiska po fakcie,
    promień wymagałby pomiaru (w kierunku 135° strefa zaczyna się od 0.30 m), a wszystkie
    ewaluacje L2/L3 trzeba by powtórzyć;
  - *ruch częściowy przy porażce IK* zamiast stania - usuwa zakleszczenie, ale zmienia tor
    sterowania, co unieważnia SAC L1/L2 i demonstracje (ta sama zasada co przy
    `MAX_JOINT_VEL`).

  **Uwaga na DP:** zero-shot z demo L2 może trafić w tę samą strefę z tego samego powodu (brak
  takich stanów w danych); DDIM z ustalonym ziarnem jest deterministyczny, więc zakleszczenie
  działa tak samo. Wtedy to porównywalny tryb porażki, nie artefakt jednej metody.

### Ewaluacja i eksperymenty - ustalenia

- Protokół: ≥50 epizodów testowych x ≥3 seedy treningowe, średnia ± odchylenie, identyczne ziarna randomizacji sceny dla wszystkich metod.
- **Raportujemy WYŁĄCZNIE ewaluację deterministyczną (`evaluate_rl`, 09.2026).** `monitor.csv`
  liczy epizody z **próbkowanymi** akcjami SAC przy zmieniających się wagach, więc miesza
  politykę z szumem eksploracji. Zmierzone: `_curriculum_v2` miał w monitorze do 17.5% sukcesów
  pełnego zadania, a deterministycznie i stochastycznie na końcowych wagach **0/50**. Monitor
  służy do diagnostyki. `evaluate_rl`: domyślnie deterministycznie, `curriculum_rate = 0`,
  seed 1000 (z dala od treningowych), przedział Wilsona 95%, licznik `release_attempts`
  (otwarcie chwytaka przy trzymanej kostce - odróżnia „nie próbuje" od „próbuje i chybia").
  Działa tylko przy zatrzymanym treningu (jedno Gazebo).
- **Na L1 ewaluacja ≈ jedna trajektoria.** Stała scena + deterministyczna polityka = ten sam
  epizod powtórzony (odchylenie zwrotu ±1.5), więc przedział Wilsona zakłada niezależność, której
  nie ma. Na L1 wynik czytać zero-jedynkowo; przedziały mają sens od L2 (100 epizodów).
- **Wybór checkpointu:** ewaluacja deterministyczna checkpointów z okresu plateau (5 epizodów na
  L1 wystarczy), nie samych końcowych wag - polityka potrafi oscylować (`_curriculum_v2`).
- **Kryteria porównania (11.2026).** Metody porównujemy pod względem skuteczności wykonania
  zadania, precyzji odłożenia obiektu, efektywności i jakości ruchu, odporności na wzrost trudności
  oraz kosztu uzyskania polityki (dane i czas uczenia). Kryterium główne: skuteczność. Każde
  kryterium ma swoją miarę - pierwsze trzy liczy `franka_task.evaluation` z jednego epizodu,
  dwa ostatnie składa `eval_report` z kilku ewaluacji i z katalogu treningu:

  | Kryterium | Miara | Skąd |
  |---|---|---|
  | Skuteczność | `success_rate` + przedział Wilsona 95% | `summarize` |
  | Precyzja odłożenia | `place_xy_mean` / `_median` / `_p95` - odległość xy kostki od celu na końcu udanego epizodu | `final_cube_to_goal_xy` |
  | Efektywność ruchu | `duration_s` (czas do sukcesu), `ee_path_length` (Σ‖delta_p_EE‖) | `motion_metrics` |
  | Jakość ruchu | `joint_jerk_rms`, `joint_acc_sq_mean` (stawy), `action_delta_mean` (‖a_t − a_{t−1}‖ xyz), `gripper_switches` | `motion_metrics` |
  | Odporność | skuteczność względna: SR na L3 / SR tej samej polityki na poziomie treningowym; `recovery_steps` (kroki od perturbacji do sukcesu) | `eval_report`, `run_episode` |
  | Koszt | SAC/PPO: kroki środowiska + czas treningu; DP: liczba demo, kroki demo, czas zbierania, kroki gradientu, czas treningu | `eval_report` |

- **Miary odłożenia i ruchu liczone tylko z udanych epizodów.** Porażka biegnie do limitu kroków,
  więc zawyżyłaby czas i długość ścieżki i mieszałaby skuteczność z jakością ruchu - skuteczność
  ma już własną miarę. Skutek uboczny: przy niskim SR mediany stoją na kilku epizodach - czytać
  razem z `n` sukcesów. `place_xy` jest z góry ograniczone tolerancją sukcesu (5 cm), więc różnicuje
  metody w obrębie tolerancji, a nie mierzy błędu bezwzględnego.
- **Jerk i przyspieszenia z różnic skończonych `dq_arm` próbkowanego co krok sterowania (~51 ms),
  uśrednione po czasie epizodu.** JTC interpoluje w 1 kHz, my widzimy 20 Hz, więc to miara
  **względna** między metodami (ten sam tor sterowania), nie bezwzględny jerk ramienia.
  Uśrednienie zamiast całki, żeby dłuższy epizod nie był karany dwa razy - długość mierzy
  `duration_s`. `dt` = `sim_dt_mean` epizodu (rzeczywisty okres, ~0.051 s), nie nominalne 0.05.
  `action_delta_mean` dodane, bo pokazuje różnicę na poziomie polityki: DP zmienia akcję skokowo
  na granicy chunka (co `T_a` kroków), SAC deterministyczny - co krok.
- **Koszt treningu.** SAC/PPO: czas z `monitor*.csv` (suma po wznowieniach, ucięta na
  `num_timesteps` ewaluowanego modelu) - zawiera też epizody powtórzone po wznowieniu, bo to
  realny koszt. Run wznowiony z wag innego runu (np. `_curriculum_v2`) pokazuje tylko własny
  odcinek - koszt łańcucha trzeba zsumować ręcznie. DP: od 26.11.2026 `train_dp` zapisuje
  `wall_time_s` w `metrics.csv`; dla wcześniejszych runów czas szacowany z czasów plików
  (`config.json` → checkpoint), oznaczony `~`. Koszt DP liczymy łącznie: zbieranie demo
  (z `summary.json` zbioru) + trening; projekt eksperta to koszt jakościowy, poza liczbami.
- Efektywność próbkowa - dwie osie: kroki środowiska (RL) vs koszt demonstracji (DP); raportować obie.
- **Hipoteza na L3 (najciekawszy potencjalny wynik):** chunking DP (otwarta pętla przez T_a kroków) vs reaktywność RL co krok - przewaga DP z L1/L2 może stopnieć/odwrócić się przy perturbacjach; ablacja T_a vs smoothness.
- Gazebo ↔ Gym: krokowanie symulacji przez serwis `/world/<name>/control` (`multi_step`) albo pauza+odpauzowanie - bez tego trening niepowtarzalny i wolny. Argument za Gazebo mimo to: integracja ROS 2 + realizm stacku sterowania (MuJoCo/Isaac = standard społeczności RL, odnotować).
- **Wdrożenie krokowania: etapowe (decyzja 08.2026).** Faza 1 - symulacja leci swobodnie,
  wrapper odmierza `dt` z `/clock` (`use_sim_time=True`); pozwala szybko domknąć end-to-end
  i testować IK oraz reward. Faza 2 - podmiana na `multi_step` przez `ros_gz_interfaces/srv/ControlWorld`.
  Warunek projektowy: cały kontakt z czasem schowany za **jedną** metodą `reserve_t(dt)` w warstwie
  ROS, więc faza 2 nie dotyka `gym_env`. Ryzyko fazy 2 do rozstrzygnięcia w implementacji: wyścig
  między publikacją trajektorii a krokiem świata (komenda musi dojść do JTC zanim ruszymy sim).
  Miarą, kiedy faza 2 jest konieczna, jest test determinizmu: `reset(seed=42)` dwa razy → ta sama
  obserwacja startowa.
- **`real_time_factor` 0 (bez dławika) - 3.1x szybciej, jakość zbioru bez zmian (09.09.2026).**
  W `fr3_world.sdf` `<real_time_factor>` zmieniony z `1.0` na `0` (silnik liczy tak szybko, jak
  pozwala CPU, `max_step_size` zostaje 1 ms). Ekspert na L2/seed 0: **32.4 FPS wobec 10.5**,
  100 udanych demo w ~2.7 min zamiast ~8. Metryki jakości identyczne (`success_rate`,
  `grasp_rate` 1.000, `drop_rate`, `ik_failure_rate` 0.000, zero porażek budżetu fazy).
  Zbiór: `data/demos/demo_L2_seed0_20260909_1213/`.
  **Uwaga (13.09.2026):** wartość `real_time_factor` nie ma związku z blokadą `fr3_joint2`.
  **Nie wywoływać `set_physics` w locie** - wyłącza grawitację. Szczegóły: „Znane problemy", pkt 1.
- **Cena zdjęcia dławika: `dt` przestaje być stałe (zmierzone 09.09.2026).** `reserve_t(dt)`
  jest **ograniczeniem dolnym** - czeka, aż zegar symulacji przesunie się o `dt`, ale niczego nie
  wstrzymuje, więc każda milisekunda liczona po stronie Pythona (IK, budowa obserwacji, u RL
  dodatkowo krok gradientu SAC) to sim-time, który upływa poza kontrolą pętli, a JTC trzyma w tym
  czasie ostatnią komendę. Przy `real_time_factor=1.0` symulacja była wolniejsza od Pythona
  i przeregulowanie się nie ujawniało; przy `0` ujawnia się jako **efektywny krok większy
  i zmienny**. Ślad w danych eksperta: mediana najlepszego zbliżenia EE→kostka **0.27 mm → 0.71 mm**,
  średnia długość epizodu 50.87 → 51.77 kroku. Dla eksperta bez znaczenia (chwyt dalej 100%),
  ale **narzut na krok rośnie z ciężarem polityki**, więc przy SAC/DP przeregulowanie będzie
  większe niż zmierzone tutaj. To najmocniejszy dotąd argument za fazą 2 (`multi_step`):
  dopiero ona daje `dt` z górnym ograniczeniem.
- **Faktyczny okres sterowania pod SAC - ZMIERZONY, przeregulowanie ~1% (09.09.2026).**
  `gym_env` liczy sim-time między kolejnymi publikacjami komendy (czyli pełny okres, razem
  z IK, obserwacjami i krokiem gradientu) i raportuje `sim_dt_mean` / `sim_dt_max` w `info`;
  `train_sac.py` przepuszcza je przez `Monitor(info_keywords=...)`, więc siedzą w `monitor.csv`.
  Przebieg L1, 2000 kroków, `buffer_size=20000`:

  | Faza | `sim_dt_mean` | `sim_dt_max` |
  |---|---|---|
  | przed `learning_starts` (epizody 0-4) | 50.3-50.4 ms | 51-52 ms |
  | epizod przecinający `learning_starts=1000` | **58.0 ms** | **1039 ms** |
  | po rozgrzaniu (epizody 6-9) | 50.4-50.6 ms | 52-94 ms |

  Wniosek: **obawa o rozjazd `dt` pod RL okazała się przesadzona.** W stanie ustalonym krok
  gradientu SAC kosztuje ~1% nominalnego `dt` (0.4-0.6 ms), sporadyczne szpilki sięgają ~2x`dt`
  i są rzadkie. Sekunda w epizodzie 5 to **jednorazowa** rozgrzewka CUDA przy pierwszym kroku
  uczenia, nie stan ustalony - psuje jeden epizod na przebieg. Faza 2 (`multi_step`) zostaje
  potrzebna dla **determinizmu** (`check_env`, powtarzalność ziaren), ale nie jest już warunkiem
  sensownego treningu SAC. Miarę zostawiamy włączoną: jeśli `sim_dt_mean` odjedzie od nominalnego
  `dt` przy DP (inferencja DDIM jest wyraźnie droższa od MLP), zobaczymy to w `monitor.csv`
  zamiast zgadywać.

---

## Struktura repozytorium

Repo: `~/Inżynierka/DiffRL-Panda/`

```
DiffRL-Panda/
├── docker/
│   ├── Dockerfile
│   ├── docker-compose.yml
│   ├── ros_entrypoint.sh
│   └── .env.example
│
├── src/                              # ROS 2 workspace (colcon)
│   ├── franka_sim/                   # Pakiet ament_cmake: scena Gazebo + launch files - ISTNIEJE
│   │   ├── launch/bringup.launch.py
│   │   ├── urdf/fr3_gazebo.urdf.xacro
│   │   ├── worlds/fr3_world.sdf      # ground plane + stół + kostka
│   │   └── config/controllers.yaml
│   │
│   ├── franka_task/                  # Pakiet ament_python: zadanie wspólne dla WSZYSTKICH metod (29.10.2026)
│   │   ├── config.py                # stałe (progi, wagi reward, geometria) - ZERO ROS
│   │   ├── kinematics.py            # FK + jakobian (pinocchio), ZERO ROS
│   │   ├── inverse_kinematics.py    # DLS + clip workspace/limity, ZERO ROS
│   │   ├── observations.py          # obs_dict (SI) + normalizacja, ZERO ROS
│   │   ├── urdf_utils.py            # strip_finger_mimic, ZERO ROS
│   │   ├── expert.py                # skryptowany ekspert (automat 8 faz), ZERO ROS
│   │   ├── ros_bridge.py            # jedyne miejsce z rclpy; reserve_t(dt)
│   │   ├── gym_env.py               # Wrapper Gymnasium ↔ ROS 2
│   │   ├── perturbations.py         # sampler perturbacji L3, ZERO ROS
│   │   ├── collect_demos.py         # pętla wykonawcza eksperta: diagnostyka + zapis demo
│   │   ├── evaluation.py            # run_episode / summarize / Wilson - protokół ewaluacji wszystkich metod
│   │   └── test/                    # pytest - uruchamialny bez Gazebo
│   │
│   ├── franka_rl/                    # Pakiet ament_python: SAC, PPO (stable-baselines3)
│   │   ├── train_sac.py             # --resume, --curriculum-rate, --checkpoint-freq
│   │   ├── train_ppo.py             # PPO, ten sam env/nagroda/curriculum co SAC
│   │   ├── evaluate_rl.py           # wczytanie modelu SB3 (SAC/PPO) + protokół z franka_task → evaluation/
│   │   ├── random_baseline.py       # baseline losowej polityki (diagnostyka środowiska)
│   │   └── run_config.py            # run_config.json: flagi, wersje, hashe kodu
│   │
│   └── franka_diffusion/             # Pakiet ament_python: Diffusion Policy (założony 08.10.2026)
│       ├── dataset.py               # czyta gotowe pliki demo z data/demos/ - ZERO ROS
│       ├── model.py                 # U-Net 1D + FiLM - ZERO ROS
│       ├── policy.py                # DDPM (trening) / DDIM (inferencja) - ZERO ROS
│       ├── train.py                 # pętla treningowa, EMA, checkpointy - ZERO ROS
│       └── eval.py                  # jedyny plik importujący franka_task (rollout)
│
├── evaluation/                       # Automatyczny protokół ewaluacji
├── data/                             # Demonstracje, checkpointy, wyniki (gitignored)
└── docs/
```

Podział na pakiety ROS 2:
- `franka_sim` → `ament_cmake` (launch files, konfiguracja Gazebo, URDF)
- `franka_task`, `franka_rl`, `franka_diffusion` → `ament_python`; zależności:
  `franka_rl → franka_task ← franka_diffusion`, `franka_task → franka_sim`

**Wydzielenie `franka_task` z `franka_rl` (29.10.2026).** Do tej pory środowisko, IK, obserwacje,
perturbacje, ekspert, zbieranie demo i protokół ewaluacji siedziały w `franka_rl`, a
`franka_diffusion` importował je stamtąd. Działało, ale kierunek zależności mówił „DP jest
dobudówką do RL", a zasada uczciwości porównania mówi coś odwrotnego: jedno zadanie, jeden tor
sterowania i jeden protokół ewaluacji, na których stoją dwie **równorzędne** metody. Po podziale
struktura pakietów wyraża tę zasadę wprost (do diagramu architektury w pracy). Pierwotny szkic
zakładał `franka_task` od początku; nie powstał, bo przez pierwsze tygodnie istniała tylko jedna
metoda. Przeniesienie bez zmian zachowania: przeniesione pliki różnią się od wersji sprzed
podziału wyłącznie importami (sprawdzone parami względem HEAD), zestaw 172 testów identyczny,
wytrenowane modele SAC L1/L2 i PPO (z `VecNormalize`) oraz checkpoint DP ładują się bez zmian -
zipy SB3 nie przechowują ścieżek do modułów projektu. Przy okazji `evaluate_sac` → `evaluate_rl` (obsługuje SAC i PPO; symetrycznie do `eval_dp`) - starsze notatki i nazwy katalogów w `evaluation/` się nie zmieniają. Dwie pułapki przy takiej przeprowadzce:
(1) stara kopia w `install/franka_rl` trzymała wszystkie przeniesione moduły i maskowałaby
zapomniany `import franka_rl.gym_env` - trzeba skasować `build/` i `install/` pakietu przed
rebuildem; (2) `run_config.source_hashes()` hashował tylko katalog `franka_rl`, więc bez
rozszerzenia na `franka_task` zapis runu zgubiłby hashe środowiska i nagrody.

**Zbieranie demonstracji należy do `franka_task` (do 29.10.2026 `franka_rl`), nie do `franka_diffusion` (sprostowanie 09.2026).**
Wcześniejszy szkic struktury umieszczał `data_collector.py` w `franka_diffusion`. To jest złe
miejsce: kolektor musi importować `gym_env`, czyli ciągnie `rclpy`, `xacro` i całą warstwę ROS.
`franka_diffusion` ma **czytać gotowe pliki** z `data/demos/`, a nie sterować robotem - inaczej
trening DP nie da się uruchomić bez stojącego Gazebo. Ta sama granica, która oddziela
`kinematics.py` od `ros_bridge.py`, obowiązuje między pakietami.

Z tego samego powodu ekspert jest rozbity na dwa pliki: `expert.py` (czysty numpy, testowalny
bez Gazebo) i `collect_demos.py` (pętla wykonawcza, importuje `gym_env`). Gdyby siedziały razem,
`import franka_task.expert` w teście jednostkowym zaciągnąłby cały stos ROS i testy eksperta
przestałyby chodzić poza kontenerem z żywą symulacją.

---

## Stan implementacji - co działa

### Docker
- **Obraz bazowy:** `ros:jazzy-ros-base` + `ros-jazzy-desktop` (zainstalowane w całości zamiast pojedynczych paczek)
- **Dodatkowe paczki ROS 2:** `ros-jazzy-ros-gz`, `ros-jazzy-gz-ros2-control`, `ros-jazzy-moveit`
- **PyTorch z PyPI** (`pip install torch torchvision`, **bez** `--index-url download.pytorch.org` - CDN PyTorcha blokowany przez sieć, SSLV3_ALERT_HANDSHAKE_FAILURE). PyPI też daje build CUDA; jeden obraz, GPU na PC i CPU na laptopie automatycznie.
- **Pin `setuptools<81`** (warstwa po instalacjach pip). setuptools ≥ 82 nie zawiera już `pkg_resources`, a `/usr/bin/rosdep` go importuje → build wywalał się na `rosdep install` z `ModuleNotFoundError`. Instalacje pip podmieniają systemowy setuptools na najnowszy z PyPI, więc pin **musi** być po nich. W tej samej warstwie asercja `python3 -c "import pkg_resources"`, żeby regresja wywaliła się od razu, a nie 15 minut później.
- **Franka ze źródeł:** klonowane `franka_description` + `franka_ros2` (branch `jazzy`), budowane TYLKO `franka_description` i `franka_msgs` (`--packages-select`)
- **docker-compose:** jeden serwis `sim`, volumes montują `src/`, `evaluation/`, `data/`; `/dev/dri` + rezerwacja GPU nvidia (capabilities `gpu, graphics, display, compute, utility`) - renderowanie GUI przez GPU
- **Entrypoint + `.bashrc`:** sourcowanie ROS i `franka_ws` automatyczne, `docker exec` działa bez ręcznego `source`
- **`GZ_SIM_RESOURCE_PATH` jako `ENV`** w Dockerfile → meshe FR3 ładują się bez eksportu

### Franka FR3 w ROS 2 - środowisko sterowania DZIAŁA
- Własny wrapper `fr3_gazebo.urdf.xacro`: bazowy opis + `<ros2_control>` (position command, position+velocity state) + plugin `gz_ros2_control` + link `world` i fixed joint `world_to_base`
- `bringup.launch.py`: Gazebo headless (`-r -s fr3_world.sdf`) + most `/clock` + `robot_state_publisher` + spawn robota + spawnery kontrolerów sekwencjonowane przez `OnProcessExit`; dodatkowo `strip_finger_mimic` na wygenerowanym URDF
- Robot spawnuje się w pozie **ready**, trzy kontrolery `active`
- Chwyt i podniesienie kostki zweryfikowane ręcznie (`rqt_joint_trajectory_controller`)

### Pętla deweloperska pakietów `ament_python` (`franka_task`, `franka_rl`, `franka_diffusion`)
- **`--symlink-install` NIE działa dla `ament_python`** (sprawdzone na `franka_rl`: zero
  symlinków w `install/`, edycja w `src/` niewidoczna bez rebuildu). Colcon degraduje się po
  cichu do zwykłej kopii - skutek zmiany trybu editable install w setuptools ≥ 64, bez
  ostrzeżenia. Nie wracać do tej flagi.
- **Rozwiązaniem dla TDD jest `src/franka_rl/conftest.py`.** pytest w trybie importu
  „prepend" wstawia katalog zawierający `conftest.py` na początek `sys.path`, więc
  `import franka_rl` rozwiązuje się do `src/franka_rl/franka_rl/`, a nie do kopii w
  `/ws/install/`. Dzięki temu testy jednostkowe (`kinematics.py`, `ik.py` - zero ROS) lecą bez
  `colcon build` i bez Gazebo. **Nie kasować.** `colcon build` jest potrzebny dopiero, gdy
  moduł ma działać jako zainstalowany pakiet (`ros2 run`, launch, skrypty treningowe).
  Od podziału (29.10.2026) każdy z trzech pakietów ma własny `conftest.py`; ten w `franka_rl`
  i `franka_diffusion` dodatkowo wstawia na `sys.path` źródła `franka_task`, bo prepend dotyczy
  tylko katalogu z conftestem - bez tego testy brałyby `franka_task` z `install/` (stara wersja
  albo brak pakietu). Detekcja symulacji (marker `sim`) jest w conftestach `franka_task` i `franka_rl`.

  Plik był początkowo pusty (efekt dawała sama jego obecność); od 09.2026 ma **drugie,
  niezależne zadanie** - autodetekcję żywej symulacji. To zmienia zasadę „nie kasować"
  z ezoterycznej w oczywistą, ale obie role trzeba trzymać w głowie osobno: usunięcie
  hooków nie przywraca stanu „pusty, ale potrzebny", tylko psuje jedną z dwóch rzeczy.
- **Testy dzielą się markerem `sim`, nie zmienną środowiskową (decyzja 09.2026).** Testy
  wymagające stojącego `bringup.launch.py` są oznaczone `@pytest.mark.sim`; `conftest.py`
  raz na sesję sprawdza, czy symulacja żyje, i pomija je z czytelnym powodem, gdy nie żyje.
  Jedna komenda (`pytest src/franka_rl/test`) działa w obu światach: bez Gazebo przechodzi
  część czysta, z Gazebo całość. Odrzucono wariant z `FRANKA_SIM_LIVE=1` - gate, o którym
  trzeba pamiętać, zamienia „testy nie przeszły" w „testy się nie uruchomiły" i nikt tego
  nie zauważa.
- **Detekcja żywej symulacji sprawdza WIADOMOŚĆ z `/clock`, nie wydawcę (pułapka zmierzona
  09.2026).** Pierwsza wersja pytała `count_publishers("/clock") > 0` i dawała fałszywy
  pozytyw: procesy `ros_gz_bridge` **przeżywają `gz sim`**, więc po zabiciu samego Gazebo
  na `/clock` dalej wisi wydawca, przez którego nic nie leci. Skutek byłby gorszy niż brak
  detekcji - testy nie zostałyby pominięte, tylko zawisłyby w `reserve_t()` czekając na tick,
  który nigdy nie przyjdzie. Warunek „przyszła wiadomość" jest dokładnie tym, czego wymaga
  `reserve_t`. Praktyczna konsekwencja przy sprzątaniu: `pkill -f 'gz sim'` **nie kończy
  sesji** - mosty trzeba ubić osobno, inaczej następny przebieg testów widzi zombie-graf ROS.
- **Kontrakt Gym: `check_env` nie przechodzi w fazie 1 i nie ma prawa przejść.** Gymnasium
  wymaga bit-w-bit identycznej obserwacji po `reset(seed)` przy tej samej akcji, a przy
  free-run zegar symulacji biegnie niezależnie od pętli Gym. W testach rozbite na dwa:
  statyczna część kontraktu (obserwacja mieści się w zadeklarowanej przestrzeni, typy
  zwrotek) przechodzi normalnie, pełny `check_env` jest `xfail` z uzasadnieniem.
  **Ten `xfail` jest operacyjną miarą, kiedy faza 2 (`multi_step`) jest zrobiona** - gdy
  zacznie przechodzić, przejście się dokonało. Zastępuje to opisany niżej „test determinizmu
  resetu" konkretnym, uruchamialnym warunkiem.
- Pliki `__pycache__/`/`.pytest_cache/` tworzone przez `docker exec` są root-owe na hoście
  (ta sama przyczyna co przy colconie) - kasować z kontenera, nie `sudo` z hosta.

### Most serwisu `set_pose` - CLI, nie `config_file` (zmierzone 08.2026)

`ros_gz_bridge` 1.0.22 ma **dwie różne ścieżki kodu** do mostkowania serwisów i wybór między nimi
nie jest kosmetyczny:

- `parameters=[{'config_file': ...}]` → klasa `RosGzBridge`, która trzyma `heartbeat_timer_` (1 Hz)
  wołający `spin()`. Każdy tick ponownie woła `add_service_bridge` i **dopisuje** nowy obiekt do
  `std::vector<rclcpp::ServiceBase::SharedPtr> services_` - nic nie sprawdza, czy most już istnieje.
  Objaw widoczny: log `Creating ROS->GZ service bridge` co dokładnie 1.000 s.
  **Zmierzony skutek: RSS rośnie liniowo ~108 KB/s (1.06 MB / 10 s), czyli ~390 MB/h.** Przy
  wielogodzinnym treningu SAC to realny wyciek, nie hałas w logu.
- `arguments=['<svc>@<ros_srv_type>@<gz_req>@<gz_rep>']` → zwykły `main` w `parameter_bridge`, bez
  heartbeatu. Log leci raz, RSS płaski (zmierzone: 51036 KB stałe przez 50 s).

Używamy wariantu CLI. `ros2 run ros_gz_bridge parameter_bridge --help` potwierdza wsparcie dla
serwisów w CLI - mit, że serwisy wymagają YAML-a, jest fałszywy. Zweryfikowane funkcjonalnie:
`ros2 service call .../set_pose` → `success=True`, kostka faktycznie przeskakuje `(0.5,0)→(0.45,0.15)`
potwierdzone na `/model/cube/odometry`. `config/bridge.yaml` jest po tej zmianie martwy.

### Gazebo Harmonic
- Headless działa: `gz sim -s -r <world>`
- **GUI działa** - mit „Wayland to uniemożliwia" okazał się fałszywy, brakowało wyłącznie `xhost +local:docker` na hoście (XWayland). Klient `gz sim -g` dołącza do headless serwera z bringupa. GUI = podgląd/debug, trening zawsze headless.
- Scena `fr3_world.sdf`: ground plane + stół główny (0.6x0.8x0.4, static, pose `0.5 0 0.2`) +
  dwa stoły docelowe (0.25x0.25x0.4, static, pose `0 ±0.525 0.2`) + kostka 5 cm (masa 0.05 kg, `mu=1.0`)

### Cel zadania - dwa boczne stoły zamiast punktu w powietrzu (decyzja 08.2026)

Cel = środek blatu jednego z dwóch bocznych stołów: `(0, ±0.525, 0.425)`. Stoły stoją po lewej i
prawej stronie robota (90° w Z względem stołu głównego), robot jest w środku trójkąta.

- **Odrzucone: cel w powietrzu** (Fetch / panda-gym). Formalnie działa - sukces sprawdza się w
  chwili, gdy robot trzyma kostkę w tolerancji, epizod się kończy. Ale to zadanie „przynieś obiekt
  do pozy", nie „odłóż"; słabo broni się w opisie ewaluacji pracy o pick & place.
- **Odrzucone: podest wyższy od blatu.** Miał wymuszać podniesienie pionowym stopniem. Zbędny -
  szczelina daje to samo, a każdy centymetr wysokości to ryzyko kolizji dla DLS-IK, który nie
  unika przeszkód.
- **Wybrane: szczelina zamiast wysokości.** Boczne stoły są w `x∈[-0.125, 0.125]`, główny zaczyna
  się na `x=0.2` → przerwa ~7.5 cm nad podłogą przy kostce 5 cm. Popychanie nie ma rozwiązania:
  kostka spada, zamiast wjechać na stół docelowy. Degeneracja „pick & place → push" znika bez
  żadnych sztuczek w reward. Sukces jest sprawdzalny w stanie ustalonym (kostka *leży*, `‖v‖≈0`),
  co jest mocniejszą definicją niż migawka w powietrzu.
- **Dwa stoły, nie jeden** - wymusza ruch w obie strony (joint1 ±90°), daje symetryczne pokrycie
  workspace i bimodalny rozkład celów (atut dla DP, uczciwy test dla SAC). Jeden stół pozwalałby
  nauczyć się stałej trajektorii, co osłabiałoby wymowę L2.
- Rozkład celów wg poziomu: **L1** cel stały (lewy), **L2/L3** losowo 50/50 lewy/prawy.
  Rozkład celów jest dwupunktowy, ale wektor `cube→goal` w obserwacji pozostaje ciągły, bo
  losowana jest pozycja startowa kostki (`x∈[0.4,0.6]`, `y∈[-0.2,0.2]`).
- Jitter pozycji na blacie docelowym świadomie pominięty: stół 0.25 m przy kostce 5 cm daje mały
  zapas od krawędzi, a bimodalny cel już realizuje sens L2.

**Konsekwencje do zweryfikowania w symulacji (nie policzone, tylko oszacowane):**
- **Zamrożona orientacja przy 90° - ZWERYFIKOWANE, zapas duży (08.2026).** Test kinematyczny
  (DLS-IK, marsz po 5 cm z `q_init` z poprzedniego kroku - tak jak zrobi to polityka):
  oba cele `(0, ±0.525, 0.425)` osiągalne z błędem **0.50 mm**, cała strefa spawnu kostki
  (9 punktów) ≤ 0.61 mm, pełny transport (chwyt → lift → przeniesienie → odłożenie) w obu
  kierunkach bez potknięcia. **0 porażek IK na 154 waypointów.** Błąd orientacji ≤ **0.01°** -
  potwierdza sens decyzji o jakobianie 6x7 (orientacja realnie regulowana, nie dryfuje).
  joint7 wykorzystuje `-0.601 … +2.172` przy limitach `±3.051`; najmniejszy margines do limitu
  ze wszystkich 7 stawów to **0.720 rad (~41°)**. Wcześniejsze oszacowanie `π/4 ± π/2` było
  pesymistyczne. **Wariant awaryjny z 5D więzami (yaw swobodny) nie jest potrzebny.**
  Zastrzeżenie: to czysta kinematyka TCP - model kolizyjny nie był ładowany do pinocchio, więc
  test **nie** mówi nic o kolizjach ze stołami, autokolizjach ani o nadążaniu JTC.
- **Dystans transportu ~0.73 m** (kostka `(0.5,0)` → cel `(0,±0.525)`). Przy 5 cm/krok min. ~14
  kroków samego przenoszenia; `max_episode_steps=200` starczy. **Aktualizacja (10.2026):** po
  `limit_joint_step` transport eksperta to 35-55 kroków, cały epizod do 129 - limit 200 dalej
  wystarcza. Zadanie wyraźnie trudniejsze niż
  typowe panda-gym (~0.15 m) → strojenie `mu` palców przestaje być odkładalne.
- **Kostka może spaść w szczelinę** (pod spodem jest podłoga `z=0`). W `step()` przerywać epizod
  przy `cube_z < 0.35` (`terminated=True`, bez bonusu), inaczej agent ciągnie 200 kroków stanu bez
  powrotu i zaśmieca replay buffer.
- **Narożniki stołu głównego przy `y=±0.4`** są blisko bocznych stołów; przedramię przechodzi nad
  tym rejonem przy joint1=±90°. Stół zwężono z 1.0 na 0.8 w `y` profilaktycznie.
  **ZAMKNIĘTE - kolizji nie ma (08.2026).** Przejazd 87 waypointów przez JTC w Gazebo (44 s,
  pełna sekwencja: chwyt w rogu strefy spawnu → lift → transport na przeciwległy stół →
  odłożenie → powrót, oba kierunki, joint1 przez ±90°): **max błąd nadążania 0.0062 rad (0.35°)**
  na 62997 próbkach `/fr3_arm_controller/controller_state`. Kolizja ze statycznym stołem
  objawiłaby się trwałym rozjazdem komenda ↔ stan, bo stół nie ustąpi. Test nie jest pusty -
  ramię faktycznie dojechało do ostatniego waypointu (`TCP = [0, -0.5246, 0.5748]`, błąd 0.47 mm).
  Metoda przydatna ponownie przy każdej zmianie geometrii sceny: mierz `error.positions`
  z `controller_state`, próg podejrzenia ~0.1 rad.

---

## Znane problemy i TODO

### Otwarte
1. **Zawieszony staw po długiej serii testów** - po dłuższej pracy w tym samym kontenerze
   zaobserwowano staw niereagujący na komendy mimo `claimed` w `list_hardware_interfaces`.
   Naprawia `docker compose restart sim`. Przyczyna nierozpoznana; jeśli wróci w pętli treningu,
   będzie wymagać diagnozy (podejrzenie: stan `gz_ros2_control` po wielu re-spawnach).

   **Wrócił w pętli treningu - sygnatura zmierzona (12.09.2026).** Przebieg SAC L1 z PBRS
   (`sac_L1_seed0_20260912_1947`). Około epizodu 55-60 (~11-12k kroków) polityka wyprowadziła
   **`fr3_joint2` na dolny limit** i staw z niego nie zszedł: odczyt na żywo `q2 = -1.836` przy
   limicie URDF `lower="-1.8361"`, pozostałe sześć stawów dokładnie w `Q_READY`, kostka
   w pozycji domyślnej, palce otwarte. `‖q − Q_READY‖ = 1.051` przy `TOL = 0.05`.
   Nie jest potwierdzone, że to ten sam mechanizm co pierwsza obserwacja - wtedy nie
   sprawdzano, czy staw stał na limicie.

   - **Maskował się jako postęp.** Od epizodu ~60 `min_ee_to_cube` = **0.5425 m identycznie
     w każdym epizodzie** (median = best w każdym bloku), zero chwytów i upuszczeń, a mimo to
     `ep_rew_mean` rosło do +2.4. Stan się nie zmienia, więc każdy krok płaci stałe `(γ−1)·Φ`:
     przy tej pozie `Φ = −(0.5425 + 0.7245) = −1.267` → +0.0127/krok → ×200 ≈ +2.5
     (zmierzone +2.445). Równolegle `critic_loss` spadł do 8.6·10⁻⁵ (nieruchomy świat jest
     idealnie przewidywalny), a `ent_coef` do 2.3·10⁻⁴ (akcje nie mają wpływu, więc eksploracja
     jest bezwartościowa). Wszystkie trzy wyglądały jak zbieżność.
   - **Sygnał, który to zdradził:** `min_ee_to_cube` liczy także obserwację z `reset()`, a
     w pozie ready EE jest 0.2027 m od kostki. Wartość powyżej 0.2027 jest więc **niemożliwa przy
     działającym resecie** - to jest jednoznaczny detektor, niezależny od interpretacji nagrody.
   - **Punkt odniesienia dla `ep_rew_mean` pod PBRS:** `Monitor` loguje sumę **niezdyskontowaną**.
     Zdrowy 200-krokowy epizod bez chwytu, startujący z ready, daje ≈ `0.01 · 0.928 · 200` ≈
     **+1.86**. Wartość w tym rejonie to linia bazowa, nie postęp; alarmem jest dopiero stałe
     `min_ee_to_cube` między epizodami.
   - **Dlaczego przeszło niezauważone:** pętla `N_SETTLE` w `reset()` robi `break` po dojechaniu
     do `Q_READY`, ale gdy ramię nie dojedzie, **po cichu wychodzi po 60 iteracjach** i epizod
     startuje z ramieniem w złej pozie. ~24k z 36k kroków przebiegu to przejścia z zamrożonego
     ramienia - bufor jest zatruty, przebiegu **nie wznawiać** (`--resume` przeniosłoby je dalej).
   - **`docker compose restart sim` naprawia tę sygnaturę - potwierdzone (12.09.2026):** po
     restarcie `fr3_joint2` wrócił na `-0.785`. Restart usuwa objaw, nie przyczynę - wiadomo
     tylko, że stan zablokowania żyje w procesie symulacji, a nie w modelu czy konfiguracji.
   - **`reset()` rzuca wyjątkiem - DONE (12.09.2026).** `for ... else` na pętli `N_SETTLE`:
     gdy ramię nie osiągnie `Q_READY`, leci `RuntimeError` z nazwą i pozycją stawu, **zanim**
     `set_cube_pose` ruszy scenę. Pilnuje tego
     `test_reset_fails_loudly_when_the_arm_cannot_reach_ready` (sprawdzony mutacją: ciche
     `pass` zamiast `raise` wywala test). Zadziałało od razu w praktyce: kolejny start SAC padł
     **w automatycznym resecie po pierwszym epizodzie**, czyli jeszcze przed `learning_starts`,
     na samych losowych akcjach - awaria okazała się nie rzadka, tylko wcześniej niewidoczna.

   **Wyzwalacz POTWIERDZONY, mechanizm w silniku NIEWYJAŚNIONY (13.09.2026).**

   - **Jak polityka trafia na limit - zmierzone offline.** `WORKSPACE_BOX` ma `x ∈ [-0.15, 0.7]`,
     czyli obejmuje też rejon przy bazie i za nią, którego z zamrożoną orientacją (chwytak
     pionowo w dół) nie da się osiągnąć. Marsz DLS-IK z `Q_READY` po 5 cm w stronę
     `(-0.15, 0, 0.42)` dociska `fr3_joint2` **dokładnie** do `-1.8361` już **po 5 krokach**
     (EE przy `x ≈ 0.06`); w stronę `(-0.15, 0, 0.65)` na limit trafia `fr3_joint6`. Stare
     `clip_to_joint_limits` przycinało do `[lower, upper]`, więc cel równy limitowi szedł
     prosto do JTC. Losowej eksploracji wystarczy kilka kroków w miarę konsekwentnie w `-x`.
     Weryfikacja workspace'u z 08.2026 (sekcja „Cel zadania") sprawdzała boczne stoły i strefę
     spawnu kostki, **nie** środek pudełka przy bazie.
   - **Odtworzone na żywej symulacji, na samym `joint2`** (komenda JTC, reszta stawów w ready):

     | Próba | Cel `joint2` | Wynik |
     |---|---|---|
     | 1 | limit + 0.05 rad, wolno (3 s) | wrócił do ready |
     | 2 | limit + 0.05 rad, krokami po 50 ms jak `step()` | wrócił do ready |
     | 3 | **dokładnie limit** `-1.8361`, wolno (3 s) | **zablokowany** |

     Warunek jest deterministyczny i nie zależy od szybkości dojazdu. Po zablokowaniu JTC
     wysyła `reference = -0.785`, a `feedback` stoi na `-1.8361000000000027` z prędkością ~0.
   - **Hipotezy sprawdzone i odrzucone:**

     | Hipoteza | Test | Wynik |
     |---|---|---|
     | ogranicznik limitów `ros2_control` odrzuca komendy | log `controller_manager` | `Enforcing command limits is disabled` |
     | za duża komenda prędkości (`gz_ros2_control` robi z pozycji prędkość, `position_proportional_gain = 0.1`) | mały krok do `-1.80` | staw stoi |
     | samo dojechanie do limitu blokuje dowolny staw | `joint7` dokładnie na `3.0508` i z powrotem | wrócił |
     | uderzenie w limit trajektorią 50 ms | `joint7`, `joint5` wbite w limit | oba wróciły |
     | grawitacja przewyższa moment stawu | pinocchio `computeGeneralizedGravity` w zablokowanej pozie | **26.9 Nm = 31%** z 87 Nm |

     Zostaje różnica, której nie zweryfikowano: na `joint2` grawitacja **dociska** staw do
     ograniczenia (moment ~27 Nm w stronę limitu), a na nadgarstku nic go nie dociska. To
     najbardziej prawdopodobny wyróżnik, ale **nie** wyjaśnienie - statycznie staw ma trzykrotny
     zapas momentu, więc „grawitacja go przytrzymuje" w prostej postaci jest obalone. Mechanizm
     siedzi gdzieś w styku ograniczenia limitu DART z komendą prędkości `gz_ros2_control`.
   - **`CLIP_MARGIN = 0.05` rad [Z]** w `config.py`, `clip_to_joint_limits` przycina do
     `[lower + m, upper − m]`. Wartość wprost z próby 1-2 powyżej. Po zmianie ten sam marsz IK
     zatrzymuje `joint2` na `-1.7861`, najmniejszy zapas do limitu we wszystkich stawach =
     dokładnie 0.0500 rad. Odpowiada praktyce realnego FR3, który też nie dopuszcza komend przy
     twardych limitach. **Wpływ na zebrane demonstracje - wnioskowany, nie sprawdzony na plikach:**
     ścieżki eksperta leżą w rejonie, dla którego test z 08.2026 dał minimalny zapas 0.72 rad,
     więc nie powinny były nigdy wejść w pas przycinany przez margines.
     **Sprostowanie (13.09.2026): margines NIE rozwiązał problemu.** Kolejny przebieg SAC
     (`sac_L1_seed0_20260913_1652`, `ent_coef=0.1`) zablokował `joint2` po 86 epizodach (17.2k
     kroków), mimo że zainstalowany pakiet miał margines (sprawdzone `cmp` src ↔ install). Cele
     z IK nie schodziły poniżej `-1.7861`, a staw i tak dotknął `-1.8361` - przyczyna niżej.
     Zostaje jako zabezpieczenie, ale przy przestrzeleniu ~0.04 rad (pomiar niżej) zapas jest
     na styk. Próba 2 z tabeli powyżej sprawdzała tylko pozycję końcową, nie minimum w trakcie
     ruchu - „wrócił do ready" nie wyklucza, że staw po drodze dotknął limitu.

   **Właściwa przyczyna: ucieczka stawu przy szybkich komendach (13.09.2026). Mechanizm
   NIEZNANY, naprawy BRAK. „Obejście" przez `set_physics` WYCOFANE - wyłączało grawitację.**

   - **Offline: polityka zleca szybsze ruchy, niż staw wykona.** Losowa polityka przez prawdziwe
     IK (60 epizodów, 12k kroków, kinematycznie): `joint2` wchodzi w pas 0.15 rad od limitu
     **207 razy**, komendy w stronę limitu sięgają **0.21 rad/krok = 4.2 rad/s**, przy limicie
     prędkości stawu w URDF **2.62 rad/s**.
   - **Pomiar na żywo, świat z poprawną fizyką.** Skrypt wysyła `joint2` z ready do celu `-1.4`
     (0.44 rad przed limitem, więc pomiar nie blokuje stawu) komendami JTC co 50 ms czasu
     symulacji i zapisuje minimum `q2` z `/joint_states`. Zadana prędkość = krok / 50 ms. Na
     świeżym bringupie (`real_time_factor` 0 z pliku, dwa przebiegi; także 1000 z pliku, RTF
     zmierzony 3.7-3.8): **1.0 rad/s - przestrzelenie 0.000; ≥ 2 rad/s - 0.44 rad, ucieczka do
     limitu -1.8361** z prędkością wbitą w 2.62 rad/s. Staw nie hamuje przy celu, tylko jedzie do
     twardego ogranicznika, a jedno dotknięcie wystarcza do blokady. Tłumaczy to, czemu margines
     0.05 rad nie pomógł. Próg w okolicy 2 rad/s (raz 2.0 rad/s dało 0.026 rad, 2.6 już ucieczkę).
   - **Hipotezy sprawdzone i odrzucone:** brak przebudowy pakietu (`cmp` src ↔ install
     identyczne); druga aplikacja wysyłająca komendy (brak procesów i innych publisherów, log
     treningu nietknięty); wartość `real_time_factor` (0 i 1000 z pliku identycznie); efekt
     „pierwszego przebiegu po starcie" (drugi przebieg na tym samym bringupie też ucieka).
   - **Błędny trop: `set_physics` (wycofany, 13.09.2026).** Wywołanie serwisu
     `/world/fr3_world/set_physics` z parametrami identycznymi jak w SDF usuwało ucieczkę
     (przestrzelenie ≤ 0.039 rad przy RTF 1, 3.8 i po `set_pose`), więc trafiło do
     `bringup.launch.py` jako obejście. **Skutek uboczny: po wywołaniu grawitacja praktycznie
     znika.** Kostka postawiona na 1 m wisi 0.5 s (zmierzone przyspieszenie ~0.05 m/s² zamiast
     9.81). Wszystkie pomiary „po `set_physics`" szły więc bez grawitacji - pokazują tylko, że
     bez ciężaru ramienia staw nie ucieka, co wskazuje na **grawitację jako składnik
     mechanizmu** (przy odchyleniu do tyłu ciągnie `joint2` w stronę limitu), ale **nie** jest
     naprawą. Statycznie moment grawitacji to 27 z 87 Nm, więc to nie jest proste „ciężar
     przewyższa staw" - mechanizm dynamiczny pozostaje niewyjaśniony. Launch przywrócony z gita
     (`f571e2a`), `franka_sim` przebudowany.
     **Lekcja do metody:** poprawkę sprawdzano wyłącznie na objawie (przestrzelenie), bez kontroli
     skutków ubocznych w innej części fizyki. Test swobodnego spadku trwa sekundę i wykryłby to
     od razu.
   - **Przebieg `sac_L1_seed0_20260913_1748` (~53k kroków) - NIEWAŻNY**, trenowany bez grawitacji.
     Objawy w `monitor.csv`: `min_ee_to_cube` do **0.99 m** przez kilkanaście epizodów z rzędu
     (przy działającym resecie maksimum to 0.2027), kostka dryfująca po muśnięciu w linii prostej
     ze stałą prędkością (z: 0.90 → 3.54 m przy |v| = 0.27 m/s), 7 epizodów `dropped`, zero chwytów.
     Wcześniejsze przebiegi i zbiory demonstracji `set_physics` nie dotyczy.
   - **Wpływ na wcześniejsze dane - wnioskowany:** zbiory demonstracji (07.09 przy RTF 1.0,
     09.09 przy RTF 0) zbierano w świecie, w którym szybkie komendy uciekają. Ekspert ma 100/100
     sukcesów i `drop_rate` 0.000, co sugeruje, że jego ruchy nie przekraczały progu, ale prędkości
     stawów nie były logowane. Czy świat przy RTF = 1 bez `set_physics` też ucieka, **nie
     sprawdzono**.
   - **TODO:**
     1. ~~**Ograniczyć zmianę stawów na krok** w `step()`.~~ **DONE** - `limit_joint_step` +
        `MAX_JOINT_VEL = 1.0` rad/s (`|delta_q| ≤ 0.05` rad przy `dt = 0.05`). Od wdrożenia zero
        blokad w ~700k kroków treningu. Mechanizm w silniku dalej niewyjaśniony - limit
        omija warunek wyzwalający, nie naprawia przyczyny. Koszt i decyzja o pozostawieniu:
        „Tor sterowania".
     2. **Test `@pytest.mark.sim` na grawitację** (swobodny spadek kostki) - każda zmiana fizyki
        świata ma go przechodzić.
     3. **Test `@pytest.mark.sim` na ucieczkę** (`joint2` do `-1.4` przy ~2.6 rad/s, przestrzelenie
        < 0.05 rad) - dziś oczekiwanie: pada, dopóki pkt 1 nie jest wdrożony.
   - **TODO: poprawić `WORKSPACE_BOX`.** Margines usuwa blokadę, ale nie powód, dla którego
     eksploracja wjeżdża w rejon przy bazie: tam dalej będą porażki IK / stawy przyklejone do
     marginesu i marnowane kroki. Wymaga osobnej analizy granicy osiągalności z zamrożoną
     orientacją (np. strefa wykluczenia wokół osi bazy zamiast prostopadłościanu).
2. **Wyścig przy `multi_step`** (faza 2 krokowania) - nierozstrzygnięty do czasu implementacji.
3. **Testy curriculum i `W_RELEASE` brakujące; `test_state_cost_is_bounded` przechodzi pusto**
   (sufit `Φ ≤ 0` jest nieprawdziwy od `W_RELEASE`, sampler nie trafia w region `on_goal`).
   Brakuje też testu nowego warunku: kostka leżąca obok celu na stole celu nie kosztuje więcej
   niż trzymana w tej samej odległości.
4. **`WORKSPACE_BOX` dalej obejmuje nieosiągalny rejon przy bazie** (patrz pkt 1, TODO).

### Rozwiązane
- `GZ_SIM_RESOURCE_PATH` → `ENV` w Dockerfile, meshe się ładują
- GUI na Waylandzie → `xhost +local:docker`
- `docker exec` bez sourcowania → sourcowanie dopisane do `/root/.bashrc`
- Mimic `fr3_finger_joint2` → Opcja A (jawne sterowanie oboma palcami, `strip_finger_mimic`)
- Robot przewracający się przy kontakcie → link `world` + fixed joint `world_to_base`
- Build Dockera padający na `rosdep` → pin `setuptools<81`
- **Pierwsza komenda świeżego procesu ginie (zmierzone 29.09.2026)** → `SimInterface.wait_for_controllers()`
  wołane w `FrankaPickPlaceEnv.__init__`. Nowy węzeł potrzebuje **2.4-3.0 s** czasu
  rzeczywistego, zanim jego publisher zostanie sparowany z JTC (3 pomiary); `reset()` wysyłał
  `Q_READY` od razu i tylko raz, więc komenda przepadała, a `_go_to` po 60 krokach rzucał
  `RuntimeError`. Wyglądało jak blokada stawu (ramię nieruchome, kontrolery `active`, zegar
  tyka) i początkowo było błędnie przypisane kostce zaklinowanej w chwytaku - ramię ruszyło
  po ręcznej komendzie **bez** ruszania kostki. Trening tego nie ujawniał, bo po świeżym
  bringupie ramię już stoi w `Q_READY`; ujawniła ewaluacja startująca po epizodzie, który
  zostawił ramię gdzie indziej. Metoda osobna od `__init__`, bo `test_ros_bridge.py` tworzy
  mostek bez symulacji. To **nie** jest mechanizm blokady `joint2` z pkt 1 (tamta pojawiała się
  w środku treningu, nie na starcie procesu).
- Start curriculum nigdy się nie udawał (`curriculum_start` = False w 100%) → strażnik `dq_max`
  w `solve_ik` przy skoku ~0.6 m; naprawione `_solve_ik_path` (szczegóły: „Tor sterowania").
- Strojenie fizyki chwytu → **okazało się niepotrzebne** (07.09.2026). Odłożone do czasu, aż
  będzie ruch z polityki; gdy ten ruch nastąpił, ekspert zebrał 100/100 demo na L2 bez ani
  jednego upuszczenia (`drop_rate` 0.000). Domyślne tarcie palców z `franka_description` przy
  `mu=1.0` kostki wystarcza dla 5 cm/krok. Gałki z sekcji „Chwytak" pkt 5 zostają opisane jako
  niewykorzystane; wracać do nich dopiero, gdy `drop_rate` podniesie się przy RL albo DP
  (polityka może generować szarpnięcia, których automat 8 faz nie produkuje).

### Następne kroki
1. Naprawić `GZ_SIM_RESOURCE_PATH` w entrypoincie → potwierdzić że meshe FR3 ładują się w Gazebo - **DONE**
2. Napisać minimalny launch file w pakiecie `franka_sim` (spawn FR3 + Gazebo + ros2_control) - **DONE**
3. Zbudować scenę Pick & Place w Gazebo (stół + kostka SDF) - **DONE**
4. Skonfigurować `controllers.yaml`: JTC dla ramienia + kontroler chwytaka; rozstrzygnąć mimic - **DONE** (Opcja A)
5. Wrapper Gymnasium ↔ ROS 2 + DLS-IK - **DONE**, plan wykonawczy w `docs/plan-gym-wrapper-dls-ik.md`
6. Mosty Gazebo dla obserwacji i resetu: `dynamic_pose/info` (poza kostki), `SetEntityPose` (reset kostki) - **DONE**
7. Krokowanie Gazebo z pętli Gym, faza 2: `ControlWorld` / `multi_step` - **TODO**
8. Skryptowany ekspert zbierający demonstracje - **DONE (07.09.2026)**. `expert.py` (automat 8 faz,
   zero ROS) + `collect_demos.py` (pętla wykonawcza, flagi `--verbose`/`--save`). Pierwszy przebieg
   na żywym Gazebo, **L2, seed 0: 100/100 udanych epizodów** - `success_rate` i `grasp_rate` 1.000,
   `drop_rate` 0.000, `ik_failure_rate` 0.000, zero porażek budżetu fazy. 5087 kroków w ~8 min
   (10.5 FPS), długości epizodów 44-61 (mediana 51) przy `max_episode_steps=200`. Cele rozłożone
   49/51 lewy/prawy - bimodalność z decyzji o dwóch stołach faktycznie jest w danych.
   Zbiór: `data/demos/demo_L2_seed0_20260907_1445/` (100 plików `.npz`, 668 KB), zweryfikowany
   strukturalnie (`obs` = `action`+1, wszystko w `[-1,1]`, zero NaN).
   **Powtórka bez dławika (09.09.2026):** ten sam przebieg przy `real_time_factor=0` -
   `data/demos/demo_L2_seed0_20260909_1213/`, 100/100, 5177 kroków, **32.4 FPS**, komplet metryk
   jakości bez zmian, ta sama walidacja strukturalna przeszła. Różnice: epizody dłuższe średnio
   o ~1 krok (51.77 vs 50.87), `return_mean` −8.62 vs −7.78 (to ta sama kara za krok, nie gorsze
   zachowanie), mediana `min_ee_to_cube` 0.71 vs 0.27 mm - przyczyna opisana wyżej przy
   `real_time_factor`. Który zbiór idzie do treningu DP, jeszcze nie rozstrzygnięte; oba są
   kompletne i zgodne formatem, więc nadają się też na ablację „rozmiar zbioru vs jakość".
   **Nieaktualne od wprowadzenia `limit_joint_step`** - nie trenować na nich DP (sekcja
   „Diffusion Policy - ustalenia").
9. Trening SAC L1 - **DONE (04.10.2026)**: `sac_L1_seed0_20261004_1256`, od zera, reverse
   curriculum 0.2, 600k kroków; ewaluacja deterministyczna 50/50. Ablacja bez curriculum:
   `sac_L1_seed0_20260921_1331` (900k, 0/50).
    Trening SAC L2 - **DONE (13.10.2026)**: `sac_L2_seed0_20261012_1406_wp`, 1.5M kroków,
    deterministycznie 98/100 (lewy 50/51, prawy 48/49).
10. Ewaluacja deterministyczna `evaluate_rl` - **DONE (29.09.2026)**.
11. **TODO (kolejność):** zebranie demo L1 (nowe budżety eksperta) → SAC L1 z
    `--transport-waypoint` (jeden przepis na oba poziomy) → zebranie demo L2 → DP na L1 i L2 → wspólna ewaluacja → L3 (perturbacje)
    → opcjonalnie multimodalność (DP vs BC-MLP). Równolegle: PPO (pomiar przepustowości).
12. L3 - **DONE (26.10.2026)**: `displace` i `goal_switch` w `gym_env`, sampler w
    `perturbations.py`, flaga `--perturbation` we wszystkich skryptach, ekspert z
    przeplanowaniem (40/40 na obu perturbacjach), limit 300 kroków dla `goal_switch`.
    Zero-shot SAC L2 → L3 - **DONE (26.10.2026)**: `displace` 96/100, `goal_switch` 58/100
    (prawy → lewy 12/53, zakleszczenie na limicie `joint2` za podstawą; środowisko bez zmian).
    **TODO:** sprawdzanie zgodności perturbacji przy `--resume`, decyzja o warunku XY w
    wyzwalaczu `displace`, demo L3 z `--save`, decyzja o treningu SAC na L3 (od zera, tym samym
    przepisem; dotrenowanie L2 → L3 tylko jako ablacja), ewentualne zmniejszenie limitu
    `goal_switch` po pomiarze polityk.

---

## Kluczowe decyzje podjęte

| Decyzja | Uzasadnienie |
|---|---|
| FR3 zamiast FER (Panda) | Nowszy model, lepsze wsparcie w repo |
| `ros-jazzy-desktop` zamiast pojedynczych paczek | Szybszy start, mniej debugowania brakujących zależności |
| PyTorch z PyPI (nie z `download.pytorch.org`) | CDN PyTorcha blokowany przez sieć (SSLV3_ALERT_HANDSHAKE_FAILURE); PyPI też daje build CUDA. Jeden obraz, na laptopie fallback na CPU |
| Tylko `franka_description` + `franka_msgs` ze źródeł | Reszta repo (gripper, hardware, gazebo_bringup) ciągnie `libfranka` - zbędne w symulacji |
| Integracja Gazebo pisana od zera w `franka_sim` | `franka_gazebo_bringup` z oficjalnego repo wymaga `franka_hardware` → `libfranka` |
| Gazebo headless | Wayland na hoście uniemożliwia GUI forwarding; trening RL i tak będzie headless |
| Obserwacje state-based (oracle) | Uczciwe porównanie, mieści się w harmonogramie i mocy GPU; vision → future work |
| Akcja: 4D delta-EE, orientacja zamrożona | Task space = efektywność próbkowa; position > velocity dla DP (Chi); prostota; plan B: delta joint position |
| Własne DLS-IK zamiast MoveIt Servo | Deterministyczne, testowalne, bez węzłów MoveIt w pętli treningu |
| Jakobian 6x7 z aktywnie regulowaną orientacją | 3x7 pozwala orientacji dryfować przez epizod przy 7 DOF - chwytak przestaje patrzeć w dół |
| Pinocchio zamiast własnej kinematyki / KDL | Gotowe i przetestowane FK+jakobian; praca opisuje DLS, nie kinematykę FR3; `kdl_parser_py` niepewny w Jazzy |
| Krokowanie sim wdrażane etapowo (free-run → `multi_step`) | Szybkie domknięcie end-to-end; cały czas schowany za `advance(dt)`, więc podmiana nie rusza `gym_env` |
| Poziomy L1/L2/L3 jako argument, nie trzy klasy | Trzy klasy = trzy kopie reward i obserwacji = gwarantowany rozjazd między wariantami |
| Baza przykręcona do świata (`world_to_base`) | Free-floating model przewraca się przy siłach reakcji chwytu; odpowiada realnemu FR3 na stanowisku |
| Pin `setuptools<81` w obrazie | setuptools ≥ 82 usunął `pkg_resources`, którego wymaga `rosdep` |
| JTC (position) jako kontroler | Interpolacja = gładkość; identyczny dla RL, DP i eksperta |
| Shaped reward + kara ‖a‖², bez filtrów akcji | Sparse nierozwiązywalny w budżecie; smoothness z surowych trajektorii |
| DP: wariant CNN, trening od zera, DDIM w inferencji | Łatwiejszy tuning; oryginalny DP jest per-task, nie pretrenowany |
| Gęsty koszt stanu zamiast PBRS | PBRS: dryf `(γ−1)Φ` > sygnał, podatek za wczesne zakończenie, znikomy skok za chwyt; zero chwytów w 178k kroków |
| Człon sięgania wyłączony nad całym stołem celu (`GOAL_TABLE_BOUND`) | Klif zwolnienia: kostka obok celu −0.79/krok vs trzymanie −0.14 → wiszenie było optymalne |
| Reverse curriculum jako mieszany rozkład startów | Pułapka off-policy dla rzadkiej akcji (55/900k przejść); osobna faza = zapominanie; bez demo eksperta |
| SAC L2 od zera, nie z wag L1 | Jeden przepis na oba poziomy; polityka L1 = jedna trajektoria |
| Raportowana tylko ewaluacja deterministyczna | Monitor miesza szum eksploracji (17.5% w monitorze vs 0/50 deterministycznie) |
| `MAX_JOINT_VEL = 1.0` rad/s zostaje | Zmierzona ucieczka `joint2` od ~2 rad/s; zero blokad od wdrożenia; zmiana unieważniłaby SAC L1 i demo |
| `franka_diffusion` jako osobny pakiet | Trening DP bez ROS i bez Gazebo; zależność tylko w `eval.py` |
| L3 = perturbacje, nie przeszkoda | Przeszkoda testuje multimodalność (problem imitacji, nie RL); drogie; L3 równoważy scenariusze sprzyjające DP |
| L3: teleport kostki zamiast sił (RARL) | Wzorzec Push-T z pracy o DP; powtarzalny co do seeda; siły = metoda treningu RL i wrench plugin |
| Wyzwalanie perturbacji odległością EE-kostka, nie krokiem | Metody mają różne tempo; stały krok trafiałby w różne fazy zadania |
| Nowa pozycja kostki z pudełka o zmierzonym zasięgu IK | Bez tego część pozycji nieosiągalna - wynik mierzyłby geometrię, nie odporność |
| Osobny strumień RNG perturbacji | Sparowane porównanie L2 → L3: te same sceny dla tego samego seeda |
| `goal_switch` przy stałym progu 0.45 m od celu, nie przy obrysie stołu | Moment niezależny od trasy; koszt powrotu prawie ten sam |
| Dłuższy limit kroków i budżet TRANSPORT tylko dla `goal_switch` | L1/L2/`displace` zostają porównywalne z wcześniejszymi runami |
| Porażka `goal_switch` (limit `joint2` za podstawą) zostaje jako wynik | Prawdziwy tryb porażki polityki poza rozkładem; strefa zakazana lub ruch częściowy = zmiana środowiska po fakcie |
| Trening na L3 od zera, nie dotrenowanie z L2 | Jeden przepis na wszystkie poziomy; symetria z DP (demo L3); SAC źle znosi zmianę rozkładu bufora |
| L3 główny wynik zero-shot (trening L2 → test L3) | Bezpośrednia miara odporności; omija brak demo z przeplanowaniem w pierwszym etapie |

---

## Literatura

1. Chi et al. (2023) - Diffusion Policy: Visuomotor Policy Learning via Action Diffusion (RSS 2023)
2. Haarnoja et al. (2018) - Soft Actor-Critic (ICML 2018)
3. Schulman et al. (2017) - Proximal Policy Optimization Algorithms
4. Ho et al. (2020) - Denoising Diffusion Probabilistic Models (NeurIPS 2020)
5. Mandlekar et al. (2021) - What Matters in Learning from Offline Human Demonstrations (CoRL 2021)
6. Gallouédec et al. (2021) - panda-gym: Open-source goal-conditioned environments for robotic learning - *najbliższy setup: Panda + P&P + SAC*
7. Andrychowicz et al. (2017) - Hindsight Experience Replay (NeurIPS 2017)
8. Zhou et al. (2019) - On the Continuity of Rotation Representations in Neural Networks (CVPR 2019) - *reprezentacja 6D orientacji*
9. Heo et al. (2023) - FurnitureBench (RSS 2023) - *wzorzec przestrzeni akcji: delta-EE + chwytak z progiem, OSC 10 Hz → 1 kHz*
10. Ren et al. (2024) - DPPO: Diffusion Policy Policy Optimization (ICLR 2025, arXiv:2409.00588) - *do related work: finetuning DP przez policy gradient, pomost RL↔DP*
11. Wang et al. (2022) - Diffusion Policies as an Expressive Policy Class for Offline RL (Diffusion-QL, ICLR 2023) - *related work*
12. arXiv:2410.01220 - Effective Tuning Strategies for Generalist Robot Manipulation Policies - *delta joint position vs delta-EE, argument za planem B*
13. arXiv:2602.23408 - Demystifying Action Space Design for Robotic Manipulation Policies - *systematyczne badanie wyboru przestrzeni akcji*
14. Florensa et al. (2017) - Reverse Curriculum Generation for Reinforcement Learning (CoRL 2017) - *podstawa startów z kostką w chwytaku*
15. Ng, Harada, Russell (1999) - Policy Invariance Under Reward Transformations (ICML 1999) - *PBRS, odrzucone*
16. Laskey et al. (2017) - DART: Noise Injection for Robust Imitation Learning (CoRL 2017) - *opcja na wąski zbiór L1 dla DP*
17. Zhao et al. (2023) - Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware (ACT, RSS 2023) - *action chunking + temporal ensembling; do ablacji T_a na L3*
18. Pinto et al. (2017) - Robust Adversarial Reinforcement Learning (ICML 2017) - *perturbacje siłami, odrzucone dla L3*

---

## Dokumenty powiązane

- `docs/cheatsheet.md` - komendy operacyjne
- `docs/constants-derivations.md` - wyprowadzenia stałych liczbowych (skąd `REL_SCALE`, `λ`, progi) - ściąga pod pisanie pracy
- `docs/plan-gym-wrapper-dls-ik.md` - plan wykonawczy wrappera Gym + DLS-IK (etap bieżący)
- `CLAUDE.md` - reguły pracy w repo (walidacja przed uruchomieniem, rebuild po edycji `config/`/`launch/`/`urdf/`)
