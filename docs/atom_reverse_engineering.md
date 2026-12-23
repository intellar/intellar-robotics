# Rétro-ingénierie du M5Stack Atom & Bus Servos Feetech STS (MechArm 270 M5)

> **Documentation technique** — Démarche de découverte matérielle, protocole bas niveau, architecture de contrôle à 100 Hz et **logs bruts authentiques** capturés sur le bras réel.

---

## 1. Architecture matérielle découverte dans le MechArm 270 M5

Le MechArm 270 M5 embarque **deux ESP32** :
- **Dans la base (`COM9`) :** un **M5Stack Basic** avec écran, qui sert d'origine de simple relais série (*Transponder*) à `115 200 bps`.
- **Sur le haut du bras (`COM10`) :** un **M5Stack Atom (`ESP32-PICO-D4`, MAC `XX:XX:XX:XX:XX:XX`)**, qui est le véritable contrôleur moteur relié directement au bus des 6 servomoteurs.

En firmware stock (`pymycobot`), chaque commande traverse la chaîne bloquante `PC → M5Stack Basic → M5Stack Atom → servos`, limitant la cadence réelle à **5,7 Hz (`121,8 ms` RTT)**. En remplaçant directement le firmware de l'Atom, on élimine ce goulot d'étranglement.

### Log brut #1 — Sauvegarde d'usine bit-à-bit (4 Mo) avant tout flash
*(Découverte pratique : le convertisseur FTDI de l'Atom rejette les changements de baudrate du stub `esptool` — verrouiller `--baud 115200` garantit une lecture et des flashs 100 % fiables.)*

```text
$ esptool.py --port COM10 --baud 115200 read_flash 0x0 0x400000 atom_factory_backup.bin
esptool.py v4.9.0
Serial port COM10
Connecting......
Detecting chip type... ESP32
Chip is ESP32-PICO-D4 (revision v1.0)
Features: WiFi, BT, Dual Core, 240MHz, Embedded Flash, VRef calibration in efuse, Coding Scheme None
Crystal is 40MHz
MAC: xx:xx:xx:xx:xx:xx
Uploading stub...
Running stub...
Stub running...
Configuring flash size...
Read 4194304 bytes at 0x00000000 (atom_factory_backup.bin)
```

---

## 2. Découverte automatique du bus servos (`atom_probe`)

Sans démonter la mécanique du bras, nous avons flashé un firmware scanner léger ([main_probe.cpp](../firmware/arm/src/main_probe.cpp)) qui teste automatiquement les paires UART candidates du M5Stack Atom (`22/19`, `26/32`, `21/25`, `23/33`…) aux débits `1 000 000`, `500 000` et `115 200 bps` en envoyant des trames `PING` (`0x01`) aux IDs `1..6`.

### Log brut #2 — Scan automatique du bus sur `COM10` (< 2 secondes)
```text
> scan
[SCAN] Searching candidate Atom UART pins and baud rates...
[FOUND] Atom Header (TX=21, RX=25) @ 1000000 bps -> 6 servo(s): ID1(model=0x0309) ID2(model=0x060A) ID3(model=0x0309) ID4(model=0x0209) ID5(model=0x0709) ID6(model=0x0209)
[SCAN] All 6 joints detected! Configuration locked.
```

**Configuration matérielle verrouillée :**
- **UART2 :** `TX = GPIO 21`, `RX = GPIO 25` (*half-duplex* via buffer externe)
- **Débit :** **`1 000 000 bps` (1 Mbps)**
- **Protocole :** **Feetech STS Protocol 1.0** (Little-Endian, encodeur magnétique 12 bits `0..4095`, soit `0,088°/tick`, zéro mécanique à `2048`)
- **Modèles détectés :**
  - `ID 1` & `ID 3` : `0x0309` (`777` = **STS3215**)
  - `ID 2` : `0x060A` (`1546` = **STS3215-C**)
  - `ID 4` & `ID 6` : `0x0209` (`521` = **STS3032**)
  - `ID 5` : `0x0709` (`1801` = **STS3032+**)

### Log brut #3 — Première lecture temps réel des 6 servomoteurs (`read`)
```text
> read
ID | Status | Pos (ticks) | Angle (deg) | Load  | Volt   | Temp
---+--------+-------------+-------------+-------+--------+-----
 1 |   OK   |    2048     |    180.0    |    +0 |  7.4 V | 29 C
 2 |   OK   |    2059     |    181.0    |   +67 |  7.2 V | 35 C
 3 |   OK   |    2056     |    180.7    |   +24 |  7.4 V | 29 C
 4 |   OK   |    2047     |    179.9    |   -27 |  7.3 V | 24 C
 5 |   OK   |    2052     |    180.4    |    -8 |  7.5 V | 25 C
 6 |   OK   |    2051     |    180.3    |    +8 |  7.6 V | 24 C
```

---

## 3. Comment parler aux servos (Protocole Feetech STS @ 1 Mbps)

Implémenté dans [feetech_bus.h](../firmware/arm/include/feetech_bus.h) et [feetech_bus.cpp](../firmware/arm/src/feetech_bus.cpp).

Format de trame binaire :
```text
[0xFF] [0xFF] [ID] [LENGTH] [INSTRUCTION] [PARAM_0 ... PARAM_N] [CHECKSUM]
CHECKSUM = ~(ID + LENGTH + INSTRUCTION + Σ PARAM_i) & 0xFF
```

Deux opérations couvrent 100 % du contrôle temps réel :
1. **Lecture télémétrie groupée (`INST_READ = 0x02`) :** lecture de 8 octets à partir du registre `0x38` (`REG_PRESENT_POS`) → renvoie en une seule transaction (`~350 µs`) : `Position (2 o)`, `Vitesse (2 o)`, `Charge/PWM (2 o)`, `Tension (1 o)` et `Température (1 o)`.
2. **Écriture synchrone 6 axes (`INST_SYNC_WRITE = 0x83`, broadcast `ID = 0xFE`) :** une **unique trame de 49 octets** écrit simultanément `Goal_Position (2 o)`, `Goal_Time (2 o)` et `Goal_Speed (2 o)` (à partir du registre `0x2A`) dans les 6 servos à la fois, sans attendre de réponse.

### Log brut #4 — Premier benchmark `SYNC_WRITE` à 100 Hz sur l'Atom (`sine 6` et `sine all`)
```text
> sine 6 10 0.5 4
[SINE] 100 Hz SYNC_WRITE test on 1 servo(s): +/-10.0 deg (113.8 ticks), 0.50 Hz, 4.0 s
[SINE] Send any key to abort immediately.
[SINE] Done! SYNC_WRITE TX time: min=169 us, avg=169 us, max=182 us | max overrun=0 us

> sine all 8 0.4 5
[SINE] 100 Hz SYNC_WRITE test on 6 servo(s): +/-8.0 deg (91.0 ticks), 0.40 Hz, 5.0 s
[SINE] Send any key to abort immediately.
[SINE] Done! SYNC_WRITE TX time: min=521 us, avg=522 us, max=529 us | max overrun=0 us
```

> **Constat :** **0,52 ms (`522 µs`)** pour piloter les 6 axes à l'unisson avec **`0 µs` de jitter**, soit seulement **5 %** d'une période de boucle à 100 Hz (`10 000 µs`).

### Log brut #5 — Dump complet EEPROM & RAM usine des 6 servos (`@DUMP` sur `COM10`)
Cette lecture a permis de révéler que `J1` tournait avec les gains génériques d'usine (`P=32, D=32, I=0, punch=16`) — cause du freinage actif inversé à `6,7 Hz` — ainsi que l'existence de la boucle interne de vitesse PI (`spd_P=10, spd_I=200`) :

```text
BEGIN_SERVO_DUMP
SERVO id=1 ok=1,1,1 model=777 ret_dly=0 max_trq=1000 phase=0x0C P=32 D=32 I=0 punch=16 dead_cw=1 dead_ccw=1 prot_cur=500 res=1 ofs=1796 mode=0 prot_trq=20 ovl_trq=80 spd_P=10 spd_I=200 | en=1 acc=0 gpos=2048 gspd=0 trq_lim=1000 lock=1 pos=2049 spd=0 load=0 volt_dv=74 temp=30
SERVO id=2 ok=1,1,1 model=1546 ret_dly=0 max_trq=1000 phase=0x2D P=32 D=32 I=0 punch=3 dead_cw=1 dead_ccw=1 prot_cur=500 res=1 ofs=3083 mode=0 prot_trq=20 ovl_trq=80 spd_P=25 spd_I=200 | en=1 acc=0 gpos=2048 gspd=0 trq_lim=1000 lock=1 pos=2058 spd=0 load=75 volt_dv=72 temp=37
SERVO id=3 ok=1,1,1 model=777 ret_dly=0 max_trq=1000 phase=0x0C P=32 D=32 I=0 punch=16 dead_cw=1 dead_ccw=1 prot_cur=500 res=1 ofs=3866 mode=0 prot_trq=20 ovl_trq=80 spd_P=10 spd_I=200 | en=1 acc=0 gpos=2048 gspd=0 trq_lim=1000 lock=1 pos=2050 spd=0 load=24 volt_dv=73 temp=32
SERVO id=4 ok=1,1,1 model=521 ret_dly=0 max_trq=1000 phase=0x6C P=16 D=0 I=2 punch=0 dead_cw=3 dead_ccw=3 prot_cur=250 res=1 ofs=2852 mode=0 prot_trq=20 ovl_trq=80 spd_P=10 spd_I=200 | en=1 acc=0 gpos=2048 gspd=0 trq_lim=1000 lock=1 pos=2045 spd=0 load=1053 volt_dv=73 temp=25
SERVO id=5 ok=1,1,1 model=1801 ret_dly=0 max_trq=1000 phase=0x6C P=32 D=32 I=0 punch=0 dead_cw=0 dead_ccw=0 prot_cur=1000 res=1 ofs=1914 mode=0 prot_trq=20 ovl_trq=80 spd_P=10 spd_I=10 | en=1 acc=0 gpos=2048 gspd=0 trq_lim=1000 lock=1 pos=2056 spd=0 load=64 volt_dv=75 temp=36
SERVO id=6 ok=1,1,1 model=521 ret_dly=0 max_trq=1000 phase=0x6C P=32 D=32 I=0 punch=0 dead_cw=0 dead_ccw=0 prot_cur=1000 res=1 ofs=2687 mode=0 prot_trq=20 ovl_trq=80 spd_P=10 spd_I=200 | en=1 acc=0 gpos=2048 gspd=0 trq_lim=1000 lock=1 pos=2051 spd=0 load=24 volt_dv=77 temp=24
END_SERVO_DUMP
```

---

## 4. Comment les mouvements sont contrôlés à 100 Hz (`atom_rt`)

Dans [main_rt.cpp](../firmware/arm/src/main_rt.cpp), une boucle déterministe s'exécute toutes les **`10 ms` (`100 Hz`)** :

1. **Calibration des axes & sécurité matérielle :**
   - Polarités vérifiées face à l'URDF : `JOINT_DIR = {-1, +1, +1, -1, +1, -1}` (`J1`, `J4`, `J6` inversés).
   - Limites logicielles appliquées avant chaque trame `SYNC_WRITE`, dont **`J3 ≥ -115°`** pour protéger le connecteur USB-C de l'Atom.
2. **Mode P2P natif (`profile = 1` : `Home`, waypoints, séquences) :**
   - Le contrôleur (Intellar Engine ou PC) envoie une **seule cible + durée**.
   - L'Atom génère lui-même à 100 Hz la **spline quintique *minimum-jerk*** ($s(u) = 10u^3 - 15u^4 + 6u^5$, plafonnée à `65 °/s` et `150 °/s²`) — 100 % immunisée contre tout jitter USB ou Wi-Fi.
3. **Mode Streaming temps réel (`profile = 2` : IMU, sliders, cercles XYZ) :**
   - Réception via **ESP-NOW** (`3,2 ms` RTT, ring-buffer 8 paquets) à `50 Hz`.
   - Reconstruction de vitesse 50 → 100 Hz (`vff = 1.0`, `kp = 16.0`) + *feedforward* proportionnel servo (`30 ms`).
   - Planificateur interne du servo désactivé (`REG_ACCEL = 0`), mais boucle interne PI de vitesse engagée via `Goal_Speed` dynamique (`1,15×`, plancher `120 ticks/s`), couplée à l'amortissement de `J1` (`P = 26, D = 12, I = 1, punch = 6`, restaurable à tout moment via `@J1RESTORE`).
4. **Télémétrie non bloquante à 50 Hz :**
   - Lecture de 3 servos par tick de `10 ms` (`~1,05 ms`), renvoyée en trame binaire **CRC-16** vers l'Intellar Engine et le studio 3D PC.
