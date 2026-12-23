# Guide de flash — MechArm 270 M5 (`atom_rt`) & Teach Pendant

Ce guide explique comment **sauvegarder** le firmware d'usine du **M5Stack Atom**, **flasher** le firmware temps réel **100 Hz (`atom_rt`)**, récupérer son adresse **MAC** pour la liaison sans fil **ESP-NOW**, et **restaurer** le bras à l'état d'usine à tout moment.

> [!IMPORTANT]
> **Sécurité mécanique :**
> - Placez le bras en position de repos stable avant toute coupure ou flash (les servos relâchent le couple pendant la programmation).
> - La limite logicielle **`J3 ≥ -115°`** est verrouillée dans `atom_rt`, le pendant et le studio PC pour protéger le connecteur USB-C du M5Stack Atom.

---

## 1. Prérequis

- **Python 3.10+**
- **PlatformIO CLI** (`pip install platformio`) ou l'extension PlatformIO dans VS Code
- **`esptool`** (`pip install esptool`) — uniquement nécessaire pour la sauvegarde/restauration brute des 4 Mo de flash
- Un **câble USB-C de données** (les câbles « charge seule » ne fonctionnent pas)

---

## 2. Identifier le bon port série

Le MechArm 270 M5 contient **deux ESP32** :
- **Dans la base** : un **M5Stack Basic** (avec écran) — **ne le flashez pas** pour `atom_rt`.
- **En haut du bras** : un **M5Stack Atom (`ESP32-PICO-D4`)** — c'est lui qui pilote directement le bus des 6 servos.

Pour repérer le bon port :
1. Débranchez l'USB du M5Stack Atom (en haut du bras) et listez les ports (`Device Manager` sous Windows, `ls /dev/ttyUSB* /dev/ttyACM*` sous Linux, `ls /dev/cu.*` sous macOS).
2. Rebranchez le câble USB-C sur le **M5Stack Atom** et notez le **nouveau port** qui apparaît (ex. `COM10` sous Windows, `/dev/ttyUSB0` sous Linux).

> [!TIP]
> **Vitesse verrouillée à `115200` bps :** le convertisseur USB-série de l'Atom rejette les montées en débit du stub `esptool` (`460800`/`230400`). Utilisez toujours `--baud 115200` (déjà configuré dans `firmware/arm/platformio.ini`).

---

## 3. Sauvegarder le firmware d'usine & noter la MAC (fortement recommandé)

Avant d'écraser quoi que ce soit, faites un dump complet des **4 Mo** de la flash de l'Atom :

```bash
esptool.py --port COM10 --baud 115200 read_flash 0x0 0x400000 atom_factory_backup.bin
```

Pendant cette commande, **`esptool` affiche deux informations clés** :
- `Chip is ESP32-PICO-D4` → confirme que vous êtes bien sur l'Atom (et non sur le M5Stack Basic).
- `MAC: aa:bb:cc:dd:ee:ff` → **notez cette adresse**, elle servira à configurer le Teach Pendant sans fil (section 6).

Vérifiez également que le fichier créé fait exactement **4 194 304 octets** (4 Mo). Conservez-le en lieu sûr hors du dépôt.

*(Alternative : vous pouvez aussi vérifier que **`AtomMain`** est disponible pour votre bras dans **myStudio** d'Elephant Robotics.)*

---

## 4. Flasher le firmware temps réel (`atom_rt`)

Depuis la racine du dépôt :

```bash
cd firmware/arm
pio run -e atom_rt -t upload --upload-port COM10
```

*(Remplacez `COM10` par votre port série. PlatformIO utilise automatiquement `upload_speed = 115200`.)*

### Optionnel — tester le bus servos avec `atom_probe`
Si vous voulez simplement vérifier la communication avec les 6 servos (`ID 1..6`, `UART2 TX=21, RX=25 @ 1 Mbps`) sans lancer le contrôle temps réel :

```bash
cd firmware/arm
pio run -e atom_probe -t upload --upload-port COM10
pio device monitor -b 115200 -p COM10
```

---

## 5. Vérifier le fonctionnement

1. **Via le moniteur série** (en gardant le bras branché sur l'Atom) :
   ```bash
   pio device monitor -b 115200 -p COM10
   ```
   Vérifiez que l'ESP32 démarre proprement sans boucle de reset. Fermez ensuite le moniteur (`Ctrl+C`) pour libérer le port série.

2. **Via le Teach Pendant Studio 3D (USB)** :
   ```bash
   python tools/pendant-studio/app.py
   ```
   Ouvrez `http://127.0.0.1:5000`, sélectionnez le mode **`intellar_usb`** et le port de l'Atom (`COM10`). Les positions des 6 axes doivent apparaître en temps réel.

> [!NOTE]
> Une fois `atom_rt` vérifié, vous pouvez **débrancher le câble USB-C du haut du bras** si vous pilotez le robot sans fil via le Teach Pendant (ESP-NOW).

---

## 6. Flasher le Teach Pendant sans fil (optionnel)

1. Ouvrez [`firmware/pendant/src/main.cpp`](../firmware/pendant/src/main.cpp) et remplacez l'adresse placeholder `ARM_MAC` par la vraie adresse MAC de votre M5Stack Atom relevée à l'étape 3 :
   ```cpp
   // Exemple pour aa:bb:cc:dd:ee:ff
   static const uint8_t ARM_MAC[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF};
   ```

2. Compilez et flashez selon votre carte :
   ```bash
   cd firmware/pendant
   # Intellar Engine (ESP32-S3-N8R8) :
   pio run -e intellar_engine -t upload --upload-port COM7

   # Ou carte ESP32-S3 générique :
   pio run -e generic_s3 -t upload --upload-port COM7
   ```

3. Au démarrage du pendant (bras sous tension avec `atom_rt`), la liaison **ESP-NOW** s'établit directement sur le canal 1 (`Link=OK`, RTT ~3,2 ms).

---

## 7. Restaurer le firmware d'usine

### Méthode A — Depuis votre sauvegarde `esptool`
```bash
esptool.py --port COM10 --baud 115200 write_flash 0x0 atom_factory_backup.bin
```

### Méthode B — Via myStudio
Ouvrez **myStudio** (Elephant Robotics), sélectionnez le **MechArm 270 M5**, choisissez le port de l'Atom (`COM10`) et flashez le firmware **`AtomMain`**.

---

## 8. Dépannage rapide

| Symptôme | Cause probable | Solution |
|---|---|---|
| `A fatal error occurred: Failed to connect` ou erreur de baudrate | Débit trop élevé ou mauvais port COM | Verrouillez `--baud 115200` et vérifiez que vous êtes bien sur l'Atom (haut du bras). |
| Le port série ne s'ouvre pas dans le Studio 3D | Moniteur série PlatformIO encore ouvert | Fermez `pio device monitor` avant de lancer le studio. |
| `Link=ERR` sur le Teach Pendant | `ARM_MAC` incorrecte ou bras éteint | Vérifiez la MAC relevée à l'étape 3 dans `firmware/pendant/src/main.cpp` et reflashez le pendant. |
| Les servos ne bougent pas | Alimentation 12 V / interrupteur de la base coupé | Vérifiez que la base du MechArm est alimentée et sous tension (l'USB seul alimente l'Atom, pas les servos). |
