# Guide de validation du bus servos — MechArm 270 (Étape 1)

## 1. Contexte matériel

Le **MechArm 270 M5** utilise une architecture à deux contrôleurs ESP32 :
- **M5Stack Basic** (dans la base) : port USB vers le PC, écran, relais série vers l'Atom.
- **M5Stack Atom** (ESP32-PICO-D4, sur le haut du bras) : connecté directement au bus série half-duplex TTL des 6 servomoteurs articulaires (série **Feetech SCS/STS**, protocole type Dynamixel 1.0, **1 000 000 bps** par défaut).

> [!WARNING]
> **Avant de flasher `atom_probe` :**
> 1. Vérifiez que vous pouvez flasher/restaurer `AtomMain` via **myStudio**.
> 2. Placez le bras dans une position dégagée (loin des butées mécaniques) avant tout test de mouvement.

---

## 2. Format des paquets Feetech SCS/STS

Tous les paquets suivent le format standard Feetech (compatible Dynamixel Protocol 1.0) :

```text
[0xFF] [0xFF] [ID] [LENGTH] [INSTRUCTION] [PARAM_1 ... PARAM_N] [CHECKSUM]
```

- `CHECKSUM = ~(ID + LENGTH + INSTRUCTION + PARAM_1 + ... + PARAM_N) & 0xFF`
- Instructions clés :
  - `0x01` (`PING`) : vérifie la présence d'un servo (`ID` 1 à 6).
  - `0x02` (`READ_DATA`) : lit des registres (modèle `0x03`, position `0x38`, tension `0x3E`, température `0x3F`).
  - `0x03` (`WRITE_DATA`) : écrit un registre (ex. `TORQUE_ENABLE = 0x28`).
  - `0x83` (`SYNC_WRITE`) : envoie en **une seule trame** la position cible, le temps/vitesse à tous les servos simultanément (`ID = 0xFE` broadcast).

### Différence d'endianness importante (SCS vs STS/SMS)
- **Série STS / SMS** (ex. STS3032, STS3215, 0–4095 sur 360°) : entiers 16 bits en **Little-Endian** (`LSB` puis `MSB`).
- **Série SCS** (ex. SCS0009, SCS15, 0–1023 sur ~300°) : entiers 16 bits en **Big-Endian** (`MSB` puis `LSB`).

L'outil `atom_probe` lit le registre **Model Number (`0x03`–`0x04`)** de chaque servo détecté et permet de basculer entre les modes `STS` (LE) et `SCS` (BE) avant tout mouvement.

---

## 3. Procédure de validation avec `atom_probe`

1. **Compiler et flasher** sur le M5Stack Atom (branché en USB-C) :
   ```bash
   cd firmware/arm
   pio run -e atom_probe -t upload
   pio device monitor -b 115200
   ```
2. **Scanner le bus (`scan`)** :
   - La commande `scan` teste les paires TX/RX et broches half-duplex candidates sur l'Atom (`G26/G32`, `G22/G19`, `G21/G25`, `G23/G33`, et mode fil unique) aux débits `1000000`, `500000` et `115200` bps.
   - Elle affiche les IDs répondants (`1..6`), le modèle et la position actuelle.
3. **Lire la télémétrie (`read`)** :
   - Vérifiez que les 6 positions bougent de façon cohérente lorsque vous tournez doucement chaque articulation à la main (couple désactivé par défaut).
   - Vérifiez si les valeurs sont en Little-Endian (`STS`) ou Big-Endian (`SCS`).
4. **Tester `SYNC_WRITE` à 100 Hz (`sine <id>`)** :
   - Active le couple sur le servo `<id>` uniquement (ou `sine all` une fois validé) et exécute une petite oscillation sinusoïdale de **±5°** autour de la position actuelle à **100 Hz**, en mesurant le temps réel par cycle (`µs`) et le jitter.
5. **Consigner les paramètres confirmés** dans `firmware/arm/include/board_mecharm270_atom.h` pour passer à l'Étape 2.
