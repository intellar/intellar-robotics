# Architecture Technique — Intellar Robotics

## 1. Vue d'ensemble du système

```mermaid
flowchart LR
    subgraph Pendant["Teach Pendant (Intellar Engine / ESP32-S3)"]
        UI["UI LVGL\n(ILI9341 Touch)"]
        IMU["IMU 6-DoF\n(QMI8658 / ICM-42688-P)"]
        TP["Touchpad 4 touches\n(Home / Save / Play / Hold IMU)"]
        HAL["Couche HAL\n(board_*.h)"]
        ESPNOW_P["ESP-NOW TX/RX"]
        UI --> HAL
        IMU --> HAL
        TP --> HAL
        HAL --> ESPNOW_P
    end

    subgraph Arm["MechArm 270 (M5Stack Basic + Atom)"]
        ESPNOW_A["ESP-NOW / USB RX"]
        PLANNER["Planificateur 100-200 Hz\n(IK + Interpolation + Soft Limits)"]
        BUS["Bus Servos Half-Duplex 1 Mbps\n(SYNC_WRITE 6 axes)"]
        ESPNOW_A --> PLANNER
        PLANNER --> BUS
    end

    PC["PC (API Python/C++)"] <-->|"USB Binaire\n(921600 / 1M bps)"| ESPNOW_A
    ESPNOW_P <-->|"ESP-NOW Direct\n(~1-2 ms)"| ESPNOW_A
```

---

## 2. Firmware Bras (`firmware/arm`)

### Rôles
- **Boucle temps réel (FreeRTOS / `esp_timer`) à 100–200 Hz** :
  1. Lit la consigne active (cible articulaire, consigne cartésienne XYZ ou vitesse de jog).
  2. Résout la cinématique inverse (IK) analytique si en mode cartésien.
  3. Applique le générateur de trajectoire (profil en S / spline quintique) et vérifie les *soft limits* (angles min/max + vitesse max).
  4. Envoie une unique trame `SYNC_WRITE` vers les 6 servos en half-duplex à 1 Mbps (~0,5 ms sur le bus).
  5. Lit périodiquement la télémétrie (positions, charges, températures) sans bloquer la boucle de commande.
- **Sécurité adaptée** :
  - *Soft limits* strictes sur chaque axe avant tout envoi sur le bus.
  - Limite de couple configurable au démarrage pour protéger les engrenages.
  - Commande `ESTOP` (relâchement ou maintien immédiat) accessible depuis l'écran du Teach Pendant et l'API PC.
  - Watchdog de communication (arrêt en douceur en mode jog/IMU si aucune trame reçue depuis > 150 ms).

---

## 3. Teach Pendant Sans Fil (`firmware/pendant`)

### Architecture HAL (`include/hal/`)
Toute définition matérielle est isolée dans un fichier de carte sélectionné à la compilation :
- `board_intellar_engine.h` : brochage natif de l'**Intellar Engine** (ESP32-S3-N8R8, QIO Flash 8 Mo, OPI PSRAM 8 Mo) :
  - **I2C** : `SDA = GPIO 18`, `SCL = GPIO 8` (IMU `QMI8658` `0x6A`/`0x6B` ou `ICM-42688-P`, OLED/ToF optionnels).
  - **SPI Écran Tactile (`peri_ecran_touch` ILI9341)** : `MOSI = 11`, `SCLK = 12`, `MISO = 9`, `CS = 47`, `DC = 13`, `RST = 14`, `BL = 46`, `TOUCH_CS = 48`.
  - **Touchpad capacitif (`peri_touchpad`)** : 4 touches sur `GPIO 4, 5, 6, 7` (`Home`, `Save`, `Play/Pause`, `Hold IMU`).
- `board_generic_s3.h` : modèle de référence pour tout ESP32-S3 DevKitC + écran SPI + IMU standard.

### Modes UI (LVGL)
1. **Joints** : contrôle individuel des 6 axes (`J1`..`J6`) avec pas sélectionnable (1°, 5°, 15°) ou sliders.
2. **Cartésien (XYZ / RPY)** : déplacement linéaire de l'effecteur.
3. **Séquences** : enregistrement de waypoints, réglage de vitesse, lecture unique ou en boucle.
4. **Téléopération IMU** : maintien de la touche `Hold IMU` pour « agripper » virtuellement l'effecteur et recopier les variations d'orientation/position de la main.

---

## 4. Protocole de communication (`common/protocol/intellar_protocol.h`)

Le même format de trames binaires compactes (structures packées avec en-tête, type de message, numéro de séquence et CRC-16/CCITT) est partagé entre :
- **ESP-NOW** (charge utile max 250 octets, trames de commande < 48 octets pour une latence minimale).
- **USB Série** (encapsulé avec délimitation COBS ou en-tête `0xAA 0x55` + longueur + CRC).
