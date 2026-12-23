# Intellar Robotics

**Intellar Robotics** est une pile logicielle temps réel open source qui transforme le bras robotique **Elephant Robotics MechArm 270 M5** en un robot fluide à **100 Hz**, pilotable **sans fil (`3,2 ms` RTT)** depuis un **Teach Pendant tactile + IMU** basé sur l'**Intellar Engine** (ou tout ESP32-S3 générique grâce à la couche HAL).

> 📖 **Lire l'enquête d'ingénierie complète :** [docs/STORY.md](docs/STORY.md)
> 🌐 **Article de blog :** [intellar.ca/blog/robotics](https://www.intellar.ca/blog/robotics)
> 🛠️ **Page du projet :** [Hackaday.io](https://hackaday.io/project/207865-rewriting-the-mecharm-270-firmware)
> 🎬 **Démo vidéo :** [YouTube Shorts](https://youtube.com/shorts/CcCG-Co4JDA)

![Benchmark Stock vs Intellar Robotics](docs/images/bench_stock_vs_intellar.png)

---

## Résultats mesurés (Stock filaire vs Intellar sans fil ESP-NOW)

| Métrique (trajectoires continues 6 s) | Firmware Stock (`pymycobot` USB) | **Intellar Robotics (Sans-fil ESP-NOW)** | Gain |
|---|---:|---:|---|
| **Cadence de contrôle effective** | `5,7 Hz` | **`50,0 Hz` → `100 Hz` `SYNC_WRITE`** | **×8,8** |
| **Latence aller-retour (RTT)** | `121,8 ms` (max `141 ms`) | **`3,2 ms` sans fil** | **×38 plus rapide** |
| **Sinusoïde J1–J3 (`Home`)** | `3,20°` RMS | **`1,23°` RMS** (`Jerk 202,9`) | **−62 % d'erreur** |
| **Sinusoïde J1–J3 (`Place Ready`)** | — | **`1,13°` RMS** (`0` freinage inversé) | **Sans saccade** |
| **Cercle XYZ continu (`Ø 50 mm`)** | `1,09°` RMS | **`0,49°` RMS** (`Jerk 137,3`) | **−55 % (< 0,5° !)** |
| **P2P `Home ↔ Place Ready`** | Saccadé | **Spline quintique 100 Hz native sur Atom** | **Zéro jitter** |

![Débogage J1 et progression A/B](docs/images/j1_debug_before_after.png)

---

## Teach Pendant Studio (PC 3D WebGL + Pont sans fil)

Le studio local (`tools/pendant-studio/app.py`, Flask + Three.js) affiche les vrais maillages `.dae` du MechArm 270 en temps réel, inclut un onglet **Bench** (`Sinusoïde`, `Cercle XYZ`, export JSON) et se connecte sans fil au bras via l'Intellar Engine (`PC → USB → Intellar Engine Core 0 → ESP-NOW → Atom`).

![Intellar Teach Pendant Studio 3D](docs/images/pendant_studio_3d.png)

> [!IMPORTANT]
> **Sécurité & restauration d'usine :**
> - Avant tout flash du M5Stack Atom (`COM10`, verrouillé à `115200` bps), suivez le [guide de flash complet](docs/flashing_guide.md) (sauvegarde 4 Mo `esptool.py` ou `AtomMain` dans **myStudio**).
> - La limite logicielle **`J3 ≥ -115°`** est verrouillée en dur dans l'Atom, le pendant et le studio PC pour protéger le connecteur USB-C de l'Atom.

---

## Stratégie de dépôts

| Dépôt | Visibilité | Contenu |
|---|---|---|
| `intellar-robotics` *(ce dépôt)* | Open Source | Firmware bras 100 Hz (`atom_rt` + `atom_probe`), firmware Teach Pendant (LVGL 9.6 + QMI8658 + HAL), boîtier 3D 2.4" FreeCAD/STEP/STL (`cad/teach_pendant_24/`), protocole binaire ESP-NOW/USB, PC 3D Studio, benchmarks et [STORY.md](docs/STORY.md). |
| `intellar-robotics-hardware` | Privé | Ancien boîtier 3D `TeachPendant28` et sauvegarde flash usine 4 Mo. |
| `intellar-engine` | Privé | PCB principal **Intellar Engine** (ESP32-S3-N8R8) et périphériques modulaires FPC (`peri_imu_chain`, `peri_ecran_touch`, `peri_touchpad`). |

---

## Architecture du dépôt

```text
intellar-robotics/
├── assets/mecharm_270_m5/             # URDF officiel (maillages .dae téléchargés au 1er lancement)
├── cad/teach_pendant_24/              # Boîtier 3D Teach Pendant 2.4" (script FreeCAD, FCStd, STEP, STL)
├── common/protocol/
│   └── intellar_protocol.h            # Trames binaires CRC-16 partagées (USB, ESP-NOW, PC Studio)
├── docs/
│   ├── STORY.md                       # Journal d'ingénierie complet & résultats intermédiaires
│   ├── architecture.md                # Architecture logicielle & matérielle
│   ├── flashing_guide.md              # Tutoriel complet : backup, flash Atom/Pendant & restauration
│   ├── web_control_guide.md           # Tutoriel du contrôle web (Teach Pendant Studio 3D)
│   ├── servo_bus_protocol.md          # Protocole bus Feetech STS 1 Mbps (TX=21, RX=25)
│   ├── benchmarks/                    # Traces JSON Stock vs atom_rt v1/v2
│   ├── diagnostics/                   # Runs A/B complets (T1..T5, T3-step, tune_t3)
│   └── images/                        # Graphiques comparatifs & capture 3D Studio
├── firmware/
│   ├── arm/                           # Firmware M5Stack Atom (ESP32-PICO-D4, PlatformIO)
│   │   ├── include/
│   │   │   ├── board_mecharm270_atom.h
│   │   │   └── feetech_bus.h          # Driver Feetech STS Protocol 1.0 (SYNC_WRITE ~522 µs)
│   │   └── src/
│   │       ├── feetech_bus.cpp
│   │       ├── main_probe.cpp         # Scanner de bus & benchmark 100 Hz embarqué
│   │       └── main_rt.cpp            # Firmware temps réel 100 Hz (quintique + feedforward + ESP-NOW)
│   └── pendant/                       # Firmware Teach Pendant ESP32-S3 + HAL (PlatformIO)
│       ├── include/
│       │   ├── hal/                   # board_config.h, board_intellar_engine.h, board_generic_s3.h
│       │   ├── lv_conf.h
│       │   ├── mecharm_ik.h           # FK/IK embarquée (< 0,3 ms sur ESP32-S3 FPU)
│       │   └── pendant_ui.h
│       └── src/
│           ├── main.cpp               # QMI8658 100 Hz + pont USB↔ESP-NOW Core 0 + séquences
│           └── pendant_ui.cpp         # Interface tactile LVGL 9.6 + LovyanGFX (IMU/AXES/XYZ/SEQ)
├── sdk/python/                        # Future bibliothèque Python standalone
└── tools/pendant-studio/              # Studio web 3D local + scripts de diagnostic A/B
    ├── app.py                         # Serveur Flask (http://127.0.0.1:5000)
    ├── arm_driver.py                  # Boucle 100 Hz perf_counter (sim / stock / intellar_usb)
    ├── kinematics.py                  # FK & IK Damped Least-Squares calibrées URDF
    ├── trajectory.py                  # Interpolateur quintique minimum-jerk
    ├── run_diag_sequence.py           # Séquence automatisée T1..T5 + T3-step + tension/charges
    └── tune_t3.py                     # Testeur rapide A/B avec oscilloscope interne @SCOPE 50 Hz
```

---

## Feuille de route

- [x] **Étape 1 — Rétro-ingénierie & validation du bus servos** : sauvegarde 4 Mo, découverte `UART2 TX=21, RX=25 @ 1 Mbps` Feetech STS Protocol 1.0, `SYNC_WRITE` 6 axes en `522 µs` (`0 µs` overrun).
- [x] **Étape 2 — Moteur de mouvement temps réel (`atom_rt`)** : spline quintique 100 Hz native (`profile = 1`), streaming *velocity feedforward* (`profile = 2`), boucle vitesse PI `gspd` avec `ACC = 0`, *soft limits* (`J3 ≥ -115°`) et amortissement `J1`.
- [x] **Étape 3 — Liaison sans fil ESP-NOW & pont Core 0** : RTT `3,2 ms`, ring-buffer 8 slots, anti-collision half-duplex, téléopération IMU `QMI8658`.
- [x] **Étape 4 — HAL, UI tactile LVGL 9.6 & Studio 3D PC** : 4 onglets embarqués (`IMU`, `AXES`, `XYZ`, `SEQ`) + studio web Three.js avec benchmarks reproductibles.
- [ ] **Étape 5 — Écran final `MSP4031` 4.0" IPS capacitif (`ST7796S` + `FT6336U`) & SDK Python standalone**.

---

## Démarrage rapide

> 📖 **Guide pas-à-pas (sauvegarde usine, flash Atom/Pendant, MAC ESP-NOW, restauration) :** [docs/flashing_guide.md](docs/flashing_guide.md)

### 1. Firmware Bras (M5Stack Atom — `115200` bps)
```bash
cd firmware/arm
pio run -e atom_rt -t upload --upload-port COM10
```

### 2. Firmware Teach Pendant (Intellar Engine ou ESP32-S3 générique)
```bash
cd firmware/pendant
pio run -e intellar_engine -t upload --upload-port COM7
# ou pour la communauté :
pio run -e generic_s3
```

### 3. Lancer le Teach Pendant Studio 3D & la séquence de diagnostic

> 📖 **Guide complet du contrôle web :** [docs/web_control_guide.md](docs/web_control_guide.md)

```bash
python tools/pendant-studio/app.py
# Ouvrir http://127.0.0.1:5000 dans le navigateur

# Optionnel — exécuter la séquence de validation automatisée T1..T5 :
python tools/pendant-studio/run_diag_sequence.py
```

---

## Licence

Distribué sous licence [MIT](LICENSE). Les firmwares d'usine d'Elephant Robotics ne sont pas inclus dans ce dépôt.
