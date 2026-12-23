# Transformer un MechArm 270 en bras robotique temps réel avec un Teach Pendant sans fil (Intellar Engine)

> **Journal d'ingénierie** — Genèse du projet, découvertes matérielles, débogage des saccades et benchmarks « Avant / Après ».

---

## 1. Le constat de départ (Pourquoi casser un robot qui « marche » ?)

Le **MechArm 270 M5** d'Elephant Robotics est une petite plateforme 6 axes super attachante, mais dès qu'on essaie de faire des trajectoires continues ou de la téléopération via l'API d'origine (`pymycobot`), le bras devient lent et saccadé.

**La cause racine que nous voulions attaquer :**
- La pile d'origine passe par un double relais série bloquant : `PC → M5Stack Basic → M5Stack Atom → bus servos`, sans planification de trajectoire temps réel fluide.
- Même si le jeu mécanique (*backlash*) et les encodeurs limitent physiquement la répétabilité autour de ±0,5 mm, le matériel interne (un ESP32-PICO-D4 connecté directement au bus série des 6 servomoteurs) a **largement** de quoi piloter le bras à 100–200 Hz en continu.

**La vision :**
1. Remplacer la pile logicielle du bras par un firmware temps réel open source (`SYNC_WRITE` à 100–200 Hz, cinématique inverse, *soft limits*, protocole binaire rapide).
2. Utiliser notre propre plateforme matérielle **Intellar Engine** (ESP32-S3-N8R8, batterie, IMU, touchpad capacitif 4 touches, écran tactile) comme **Teach Pendant sans fil** via **ESP-NOW** (~1–2 ms de latence).
3. Garder une architecture **HAL** (*Hardware Abstraction Layer*) propre dans le dépôt public `intellar-robotics` pour que la communauté puisse compiler sur un ESP32-S3 générique, tout en offrant une expérience *plug-and-play* sur l'Intellar Engine.

---

## 2. Stratégie matérielle : choisir le bon écran pour le Teach Pendant

*Évolution de notre réflexion en cours de route :*

1. **Idée initiale explorée :** un écran tout-en-un **Elecrow CrowPanel 5" ou 7" (800×480)** avec ESP32-S3 intégré.
   - *Constat :* super confortable pour un pupitre de table, mais il embarque son propre ESP32-S3 — ce qui court-circuite complètement la valeur de l'**Intellar Engine**.
2. **Pivot produit (le déclic) :** utiliser une **dalle/module sans MCU** branché directement sur le connecteur FPC 12 broches existant de `main_board` (`AFC01-S12FCC-00`).
3. **Vérification sur les schémas KiCad de `main_board` :**
   - Régulateur 3,3 V **`AP2114H-3.3TRG1` (1 A continu)** → largement suffisant pour l'ESP32-S3 + un rétroéclairage 4.0" IPS (~400–450 mA au total).
   - Connecteur FPC 12 broches : transporte déjà le bus SPI complet + `T_CS` (GPIO 48) et `T_IRQ`.
   - Grâce à la matrice GPIO de l'ESP32-S3, `T_CS` + `T_IRQ` peuvent devenir un **2ᵉ bus I2C (`Wire1`)** dédié au tactile capacitif **sans modifier une seule piste de `main_board`** !
4. **Cible retenue :** module **4.0" IPS 480×320 SPI `ST7796S` + tactile capacitif `FT6336U` (`MSP4031`)** (~22 \$ CAD) + batterie LiPo 2000–2500 mAh (`JST PH-2.0 2P`) avec interrupteur en ligne.

---

## 3. Étape 0 — Prototyper sur PC avant même de recevoir l'écran : le « Teach Pendant Studio »

Plutôt que d'attendre l'écran ou de coder à l'aveugle, nous avons construit un **studio web local en Python (Flask) + Three.js** (`tools/pendant-studio/`) qui reproduit exactement le futur Teach Pendant :
- **4 onglets de commande :** `Joints` (J1–J6), `XYZ` (cinématique inverse numérique), `Séquences` (waypoints + lecture 1×/boucle) et `IMU` (pad d'inclinaison + touche **HOLD IMU** / barre Espace).
- **Mode aperçu `Vue 480×320`** : affiche le panneau aux dimensions exactes du futur écran `MSP4031` avec la barre des 4 touches `peri_touchpad` (`HOME`, `SAVE PT`, `PLAY/PAUSE`, `HOLD IMU`).

### La galère résolue : afficher les vrais maillages 3D `.dae` du MechArm 270
Lors de précédents essais, les fichiers `.dae` d'Elephant Robotics étaient connus pour s'afficher éclatés ou mal orientés. En inspectant les fichiers XML Collada et le dépôt officiel `elephantrobotics/mycobot_ros2`, nous avons découvert les **3 causes exactes** :
1. Chaque `.dae` est exporté en **millimètres (`unit=0.001`)** avec `<up_axis>Z_UP</up_axis>` et des caméras SolidWorks embarquées.
2. `ColladaLoader` dans Three.js applique automatiquement une rotation `Z_UP → Y_UP` sur chaque fichier, ce qui casse les repères locaux de la chaîne URDF.
3. Les rotations URDF (`rpy`) utilisent l'ordre d'Euler **`ZYX`** (et non `XYZ` par défaut dans Three.js).

**Solution :** placer toute la chaîne URDF dans un repère racine `Z_UP` (`robotRoot.rotation.x = -Math.PI/2`), neutraliser l'auto-rotation de `ColladaLoader` par maillage, supprimer les caméras/lumières embarquées et appliquer `rotation.order = 'ZYX'`.
- **Résultat :** les 7 maillages (`base.dae` à `link6.dae`) s'emboîtent au dixième de millimètre et la bride tombe à **`[173,0, 0,0, 243,0] mm`** à `[0,0,0,0,0,0]` (contre **`[172,7, 0,0, 243,1] mm`** mesurés sur le vrai bras !).
- **Propreté Git :** les 23,5 Mo de `.dae` sont ignorés par Git (`.gitignore`) et téléchargés automatiquement une seule fois au premier lancement de `app.py` depuis `elephantrobotics/mycobot_ros2`.

![Intellar Teach Pendant Studio 3D](images/pendant_studio_3d.png)

---

## 4. Mesurer avant d'optimiser : Baseline « Firmware Stock »

Avant de toucher au firmware du robot, nous avons ajouté le protocole série d'origine (`0xFE 0xFE ... 0xFA` sur `COM9` à `115200` bps) et un onglet **`Bench`** dans notre studio PC pour enregistrer deux trajectoires continues de 6 secondes (avec rampe douce) :
- **Sinusoïde multi-axes (`J1 ±15°`, `J2 ±8°`, `J3 ±8°` à 0,35 Hz)**
- **Cercle XYZ continu (diamètre 50 mm dans le plan YZ à 0,35 Hz)**

### Résultats mesurés sur le firmware d'origine (Elephant Robotics Stock)
Fichiers archivés : `docs/benchmarks/benchmark_mecharm_stock_*.json`

| Test (Firmware Stock) | Fréquence effective | Latence moy. (max) | Erreur de suivi RMS | Saccade (Jerk RMS) |
|---|---:|---:|---:|---:|
| **Sinusoïde J1–J3** | **5,7 Hz** | **121,8 ms** (141 ms) | **3,20°** | **181,8** |
| **Cercle XYZ (50 mm)** | **5,8 Hz** | **120,5 ms** (141 ms) | **1,09°** | **91,3** |

> **Enseignement clé :** À peine **5,7 Hz** effectifs et **121 ms** de latence moyenne par aller-retour ! Le bras ne peut physiquement pas suivre une consigne continue fluide avec cette architecture.

---

## 5. Étape 1 — Sécurité, rétro-ingénierie du bus servos et premier test 100 Hz

### A. Sauvegarde d'usine bit-à-bit avant tout flash
Avant d'écraser le firmware du **M5Stack Atom** (en haut du bras, `COM10`, puce `ESP32-PICO-D4`, MAC `XX:XX:XX:XX:XX:XX`), nous avons :
1. Vérifié la disponibilité d'`AtomMain` dans **myStudio**.
2. Réalisé un dump complet des **4 Mo** de la flash via `esptool.py` (`atom_factory_backup.bin`, 4 194 304 octets).
   - *Découverte pratique :* le convertisseur FTDI de l'Atom rejette les changements de baudrate du stub (`460800`/`230400`) — verrouiller **`115200` bps** rend la lecture et les flashs 100 % fiables.

### B. Découverte du bus servos avec `atom_probe`
Nous avons écrit un firmware scanner (`firmware/arm`, cible `atom_probe`) qui sonde automatiquement les paires UART candidates de l'Atom. En moins de 2 secondes, il a verrouillé la configuration exacte du MechArm 270 M5 :
- **Broches UART2 :** **`TX = GPIO 21`**, **`RX = GPIO 25`**
- **Débit :** **`1 000 000 bps` (1 Mbps)**
- **Protocole :** **Feetech STS Protocol 1.0** (Little-Endian, encodeur magnétique 12 bits `0..4095`, centre `0° = 2048` ticks)
- **Les 6 servos détectés :** `ID 1..6` (modèles `0x0309`, `0x060A`, `0x0209`, `0x0709`), tension bus interne **7,4 V**, température **24–35 °C**.

### C. Premier benchmark temps réel `SYNC_WRITE` à 100 Hz
Une seule trame broadcast `SYNC_WRITE` (`0x83`) commande les 6 servomoteurs simultanément :

| Test `SYNC_WRITE` @ 100 Hz (embarqué sur Atom) | Temps de trame (min / moy / max) | Overrun / Jitter |
|---|---:|---:|
| **1 axe (`J6`, ±10°)** | `169 / 169 / 182 µs` (**0,17 ms**) | **`0 µs`** |
| **6 axes simultanés (`all`, ±8°)** | `521 / 522 / 529 µs` (**0,52 ms**) | **`0 µs`** |

> **Verdict :** **0,52 ms** pour piloter les 6 axes à l'unisson avec **0 µs de jitter** — soit seulement **5 %** du budget temps d'une boucle à 100 Hz (et ×230 plus rapide que la latence stock).

---

## 6. Étape 2 (En cours) — Firmware temps réel `atom_rt` & Comparatif Avant / Après

Nous avons ensuite flashé **`atom_rt`** (`firmware/arm/src/main_rt.cpp`) sur le M5Stack Atom :
- Boucle déterministe **100 Hz** en `SYNC_WRITE` avec *soft limits* strictes sur les 6 axes.
- Télémétrie *round-robin* non bloquante (lecture 1 servo par cycle de 10 ms → ~350 µs).
- Protocole binaire compact avec **CRC-16/CCITT** (`common/protocol/intellar_protocol.h`) connecté en direct au studio PC (`COM10`).

### Tableau comparatif mesuré : Stock vs `atom_rt v1` vs `atom_rt v2`

Fichiers archivés dans `docs/benchmarks/` (`mecharm_stock`, `intellar_usb_*-0` = v1, `intellar_usb_*-1` = v2).

| Test (6 s continu) | Version | Fréquence effective | Latence / TX moy. | Échantillons | Erreur de suivi RMS |
|---|---|---:|---:|---:|---:|
| **Sinusoïde J1–J3** | Stock (`pymycobot`) | 5,7 Hz | 121,8 ms (max 141 ms) | 34 | 3,20° |
| **Sinusoïde J1–J3** | Intellar `atom_rt v1` (USB sync) | 32,6 Hz (**×5,7**) | 20,1 ms (max 32 ms) | 195 | **1,76°** (**−45 %**) |
| **Sinusoïde J1–J3** | **Intellar `atom_rt v2` (non-bloquant + ACC=30 + lissage 100 Hz)** | **48,5 Hz** (**×8,5**) | **0,1 ms** TX (non-bloquant) | **289** | 2,61° *(déphasage filtre)* |
| **Cercle XYZ (50 mm)** | Stock (`pymycobot`) | 5,8 Hz | 120,5 ms (max 141 ms) | 35 | 1,09° |
| **Cercle XYZ (50 mm)** | Intellar `atom_rt v1` (USB sync) | 32,3 Hz (**×5,6**) | 20,5 ms (max 32 ms) | 193 | **0,84°** (**−23 %**) |
| **Cercle XYZ (50 mm)** | **Intellar `atom_rt v2` (non-bloquant + ACC=30 + lissage 100 Hz)** | **48,2 Hz** (**×8,3**) | **0,2 ms** TX (non-bloquant) | **288** | 1,32° *(déphasage filtre)* |

> **Ce que ces 3 itérations nous ont appris (évolution technique) :**
> 1. **v1 (`-0`) :** Passer de la pile d'origine au protocole binaire + `SYNC_WRITE` 100 Hz fait bondir la cadence de **5,7 Hz → 32,6 Hz** et coupe l'erreur de suivi presque par deux (**3,20° → 1,76°**), mais le *Latency Timer* Windows du chip **FTDI (16 ms)** créait encore un léger escalier à 32 Hz.
> 2. **v2 (`-1`) :** En découpant l'envoi USB non bloquant (**48,5 Hz**), en activant l'accélération interne douce **`ACC = 30`** sur les Feetech STS et en ajoutant un **lisseur 100 Hz** (`alpha = 0,35`) + calibration exacte des polarités (`JOINT_DIR = {-1, +1, +1, -1, +1, -1}`), les mouvements deviennent nettement plus fluides et les cercles tournent dans le bon sens. Le léger rebond d'erreur RMS (`1,76° → 2,61°`) est un simple **déphasage de ~20 ms** dû au filtre passe-bas — qui disparaîtra complètement dès que la **planification de trajectoire (IK + profil quintique)** tournera directement sur l'Atom !

---

## 7. Étape 3 — Premier vol sans fil : Intellar Engine + QMI8658 + LVGL 9 + ESP-NOW

Une fois `atom_rt` équipé d'**ESP-NOW** (canal fixe 1) et le câble USB retiré du haut du bras, nous avons flashé le firmware **Teach Pendant** sur l'**Intellar Engine** (`ESP32-S3-N8R8`, MAC `XX:XX:XX:XX:XX:XX`) avec le module **`peri_imu_chain`** :

- **Anecdote matérielle (sourcing IMU) :** les cartes IMU commandées avec la référence `ICM-42688-PC` (`C48586483`) embarquaient en réalité un silicium compatible **`QMI8658`** (adresse I2C `0x6A`/`0x6B`, `WHO_AM_I = 0x05`). Notre pilote détecte automatiquement `0x6A`/`0x6B`, calibre le biais gyroscopique au démarrage et exécute un filtre complémentaire à **100 Hz**.
- **Lien sans fil ESP-NOW direct :** **`Link=OK`** dès le premier démarrage (zéro configuration Wi-Fi).
- **Latence aller-retour sans fil mesurée (`RTT`) :** **`3,1 – 3,5 ms`** (aller-retour complet avec télémétrie 6 axes vérifiée par CRC-16) — soit **~35× plus rapide SANS FIL** que la pile d'origine en USB filaire (`121,8 ms`) !
- **Interface tactile embarquée LVGL 9.6.1 + LovyanGFX (320×240 paysage) :**
  - Prototype validé sur écran SPI **2,4" `ILI9341` + `XPT2046`** (après avoir diagnostiqué un tactile défectueux sur un ancien écran 2,8").
  - *Pièges résolus en cours de route :* LVGL 9.6 utilisait `RGB888` par défaut (affichage corrompu/triplé → forcé en `LV_COLOR_FORMAT_RGB565` + `setSwapBytes(true)`), et `lv_label_set_text_fmt` ne supportait pas `%f` (remplacé par `snprintf`).
  - **4 onglets autonomes :** `IMU` (jauge arc + `HOLD IMU` + `HOME` + `FIXE/LIBRE`), `AXES` (6 sliders interactifs), `XYZ` (croix directionnelle + Z + IK embarquée `< 0,3 ms` sur le FPU de l'ESP32-S3) et `SEQ` (12 waypoints mémorisables + lecture).
- **Boîtier 3D imprimable (`TeachPendant28`, privé dans `intellar-robotics-hardware`) :** conçu paramétriquement en Python/FreeCAD (`Body`, `Bezel`, `BattRetainer`, tous vérifiés *watertight*) pour loger `main_board`, l'adaptateur `peri_ecran_touch`, la LiPo 800 mAh et `peri_imu_chain` en PLA.
- **Mode pont « Middle-man » sans fil (`PC Studio → USB COM7 → Intellar Engine → ESP-NOW → Atom`) :** permet de garder la vue 3D temps réel sur PC tout en pilotant le bras sans fil via l'Intellar Engine — et quand le PC est inactif, la vue 3D reflète en direct les mouvements faits depuis l'IMU ou l'écran du Teach Pendant !

---

## 8. Étape 4 — La chasse aux saccades : 5 causes en cascade démasquées par les logs

C'est la partie la plus instructive du projet : une fois le pont sans fil PC → Intellar Engine → Atom actif, nous avons constaté des **saccades intermittentes** — surtout bras tendu en porte-à-faux (`Place Ready = [-40, 18, -20, 15, 25, -30]`), donnant l'impression d'un *« asservissement qui se corrige mais n'y arrive pas »*.

Plutôt que de deviner, nous avons instrumenté chaque maillon et résolu **5 problèmes successifs**, preuves chiffrées à l'appui :

### Itération 1 — LVGL bloque le pont USB sur le Core 1 (`20:17`)
- **Symptôme :** rafales de `93 ms` figées dans les logs (`RMS = 2,78°`, `maxJump = 3,69°`, taux d'updates réels bloqué à `14,2 Hz`).
- **Cause :** `pollUsbBridgeRx()` tournait dans `loop()` sur le même cœur que le rendu LVGL.
- **Correctif :** pont USB ↔ ESP-NOW déplacé dans une tâche FreeRTOS dédiée sur le **Core 0** (`usbBridgeTask`). Le taux réel de télémétrie **double** immédiatement (`14,2 Hz → 29,2 Hz`).

### Itération 2 — Résonance interne du servo avec `REG_ACCEL = 25` (`20:20`)
- **Symptôme :** en passant `ACC = 25` + vitesses dynamiques sur les servos, `Home → Place Ready` entre en forte résonance.
- **Cause physique :** à `ACC = 25`, le planificateur trapézoïdal interne du servo calcule une distance de freinage de $d_{\text{frein}} = v^2 / 2a \approx 8,6^\circ$. Comme notre boucle 100 Hz place la consigne seulement `1–2°` devant le servo, le servo **freine d'urgence à chaque tick**, reprend du retard, ré-accélère et re-freine !
- **Correctif :** **`REG_ACCEL = 0`** sur tous les servos pour désactiver leur planificateur interne et laisser notre boucle 100 Hz sur l'Atom gérer seule les rampes.

### Itération 3 — L'audit décisif : 3 bugs cachés trouvés d'un coup (`20:36`)
En auditant de bout en bout les traces JSON (`t = 3.515, 3.515, 3.546, 3.578, 3.578`), trois causes racines majeures sont sorties :
1. **Le piège de `time.monotonic()` sous Windows :** même avec `timeBeginPeriod(1)`, `time.monotonic()` repose sur `GetTickCount64()` (grain **`15,625 ms`**). Python dormait `31 ms`, puis envoyait **2 paquets identiques collés en `0 ms`** !
   - *Fix :* passage intégral à `time.perf_counter()` (`< 1 µs`) dans `arm_driver.py` et `trajectory.py` → cadence exacte **`50,0 Hz`** (`dt = 19,3 – 20,8 ms`).
2. **Auto-collisions radio ESP-NOW half-duplex :** les doubles paquets à `0 ms` + le `PING` Core 1 + l'écho `TELEMETRY` immédiat provoquaient des trous radio de `190` à `438 ms`.
   - *Fix :* mutex ESP-NOW multi-cœur, coupure du `PING` Core 1 pendant le flux USB, ring-buffer 8 paquets sur l'Atom et télémétrie cadencée sans collision → **`85–94 %` de télémétrie fraîche toutes les `20,0 ms`**.
3. **Trajectoire quintique 100 Hz 100 % native sur l'Atom (`profile = 1`) :** pour `Home`, `Pick Ready`, `Place Ready` et `Séquences`, l'Atom exécute lui-même le polynôme $s(u) = 10u^3 - 15u^4 + 6u^5$ (zéro jitter PC/Wi-Fi).
   - **Résultat immédiat :** **`Home ↔ Place Ready` devient impeccable**, et le **Cercle XYZ** tombe à **`0,73°` RMS** !

### Itération 4 — Dump EEPROM des 6 servos & découverte du freinage inverse sur `J1` (`20:52`)
Malgré un lien radio désormais parfait (`fresh = True` à chaque `20,0 ms`), la sinusoïde à `Place Ready` gardait une oscillation résiduelle à **`6,7 Hz`** (`Jerk = 377–475`). Nous avons alors :
1. **Extrait en lecture seule tous les registres EEPROM/RAM des 6 servos** via `COM10` :
   - `J1` (`STS3215`, `model=777`) avait les réglages génériques d'usine **`P = 32, D = 32, I = 0, punch = 16`** (avec une boucle interne vitesse PI `spd_P = 10, spd_I = 200`), alors que `J2` avait `punch = 3` et `J4` avait `P = 16, D = 0, I = 2`.
2. **Automatisé une séquence complète de 5 phases (`run_diag_sequence.py`, `T1..T5` + `T3-step`)** avec suivi de la tension (`V_min = 7,30 V` → aucune chute d'alim) et des charges `loads[0..5]` :
   - **`T3-step` (`±0,5°..±3°` sur J1 seul à `Place Ready`) :** précision statique de **`0,02°–0,13°`** dans les deux sens → **innocente la mécanique !**
   - **La preuve fumante dans `loads[0..2]` :** pendant la zone saccadée, **`J2` et `J3` sont parfaitement lisses** (`L_J2 ≈ +145 ‰`, `L_J3 ≈ +105 ‰`), tandis que **seul `J1` oscille toutes les `150 ms` entre `-144 ‰` (poussée) et `+20 ‰` (couple inversé de freinage !)**, allant jusqu'à faire rebondir le bras en arrière !
   - **Explication physique :** lors d'un démarrage lent en porte-à-faux, J1 décroche à `~45 °/s` (2× la consigne `22 °/s`) ; son terme dérivé `D = 32` pile à l'envers (`+20 ‰`), claque le jeu d'engrenage et arrête net le moteur → cycle limite auto-entretenu à `6,7 Hz`.

### Itération 5 — Oscilloscope interne `@SCOPE` 50 Hz & réglage chirurgical A/B (`21:08`)
En ajoutant un réglage à chaud (`@CFG`) et un oscilloscope 50 Hz (`@SCOPE`) sur `COM10`, plus le verrouillage sécurité **`J3 ≥ -115°`** (protection du connecteur USB-C de l'Atom), nous avons testé chaque levier en 10 secondes par essai (`tune_t3.py`) :

| Essai A/B sur `T3` (`Sine Place Ready`) | `RMS err` | `Jerk RMS` | Paliers (`stalls`) | Freinages inversés (`rev_brake`) |
|---|---:|---:|---:|---:|
| Baseline v4 (avant feedforward, J1 usine `32/32/0/16`) | `2,28°` | `377 – 475` | `8` | `7 – 8` |
| **Step 1a** — Velocity Feedforward seul (`vff=1.0, skv=0`) | `1,45°` | `348,4` | `5` | `5` |
| **Step 1b** — Feedforward + avance servo (`vff=1.0, skv=0.04`) | **`0,87°`** | `381,2` | `5` | `7` |
| **Step 2** — + Boucle vitesse `gspd` seule (J1 encore usine) | `0,91°` | `418,7` | `5` | `7` |
| **Step 3a** — J1 amorti `P=32, D=16, I=0, punch=6` (`gspd=0`) | `1,05°` | `284,6` | `3` | **`0`** |
| **Step 3c (Gagnant !)** — **J1 `P=26, D=12, I=1, punch=6` + `vff=1.0, skv=0.03` + `gspd=1` (`1.15×`, `ACC=0`)** | **`1,16°`** | **`192,5`** | **`3`** *(sommets seuls)* | **`0`** |

> **Le déclic combiné :** abaisser `D` (`32 → 12`) et `punch` (`16 → 6`) sur **J1** supprime instantanément les coups de frein inversés (`rev_brake : 8 → 0`), et engager ensuite la boucle interne PI de vitesse du STS3215 (`gspd` dynamique avec `ACC = 0`) divise encore le `Jerk` par deux (`428 → 192,5`) !

![Progression A/B sur J1 Place Ready](images/j1_debug_before_after.png)

---

## 9. Tableau récapitulatif final (du Stock d'origine au sans-fil temps réel)

Validation complète après redémarrage à froid ([diag_run_latest.json](diagnostics/diag_run_latest.json)) :

| Test (6 s continu) | Stock (`pymycobot` filaire) | `atom_rt v1` (USB filaire) | Bridge v4 (avant réglage J1) | **Intellar Final (Sans-fil ESP-NOW)** | Gain vs Stock |
|---|---:|---:|---:|---:|---|
| **Cadence effective** | `5,7 Hz` | `32,6 Hz` | `50,0 Hz` | **`50,0 Hz`** (`dt = 20,0 ms`) | **×8,8** |
| **Latence / RTT** | `121,8 ms` | `20,1 ms` | `3,2 ms` | **`3,2 ms` sans fil** | **×38 plus rapide** |
| **Sinusoïde `Home`** | `RMS 3,20°` | `RMS 1,76°` | `RMS 2,28°` · `Jerk 335` | **`RMS 1,23°` · `Jerk 202,9`** | **−62 % d'erreur** |
| **Sinusoïde `Place Ready`** | — | — | `RMS 2,28°` · `Jerk 475` | **`RMS 1,13°` · `Jerk 224,1`** | **0 freinage inversé** |
| **Cercle XYZ (50 mm)** | `RMS 1,09°` | `RMS 0,84°` | `RMS 0,80°` · `Jerk 173` | **`RMS 0,49°` · `Jerk 137,3`** | **−55 % (< 0,5° !)** |
| **P2P `Home ↔ Place Ready`** | Saccadé | — | Quintique natif | **Impeccable (100 Hz sur Atom)** | **Zéro jitter** |

![Comparatif Stock vs Intellar Sans-fil](images/bench_stock_vs_intellar.png)
