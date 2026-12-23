# Guide d'utilisation — Contrôle web (Teach Pendant Studio 3D)

Le **Teach Pendant Studio** (`tools/pendant-studio/app.py`) est une interface web locale (Flask + Three.js) permettant de piloter le **MechArm 270 M5** en temps réel, de simuler le bras sans matériel, de rejouer des séquences et de mesurer la fluidité/latence avec des benchmarks exportables.

---

## 1. Prérequis & installation

- **Python 3.10+**
- Dépendances Python :
  ```bash
  pip install flask numpy pyserial
  ```
- *(Optionnel — uniquement pour comparer avec le firmware d'usine)* :
  ```bash
  pip install pymycobot
  ```
- **Connexion Internet au 1er lancement** : le serveur télécharge automatiquement les 7 maillages 3D officiels `.dae` du MechArm 270 dans `assets/mecharm_270_m5/` (ils sont ensuite mis en cache localement et ignorés par Git).

---

## 2. Lancer l'interface web

Depuis la racine du dépôt :

```bash
python tools/pendant-studio/app.py
```

Ouvrez ensuite votre navigateur à l'adresse :

```text
http://127.0.0.1:5000
```

---

## 3. Choisir le mode de connexion

En haut à droite de l'écran, sélectionnez le mode dans la liste déroulante puis cliquez sur **Connecter** :

| Mode | Usage | Port série à choisir |
|---|---|---|
| **Simulateur 3D** | Tester l'interface, la cinématique et les séquences **sans bras** | Aucun |
| **USB — MechArm 270 (Stock)** | Piloter/comparer un bras encore en firmware d'usine (`pymycobot`) | Port du **M5Stack Basic** (base) |
| **USB — Protocole Intellar** | Piloter un bras flashé avec [`atom_rt`](flashing_guide.md) | Port de l'**Atom** (filaire, ex. `COM10`) **ou** port du **Teach Pendant** (pont sans fil ESP-NOW, ex. `COM7`) |

> [!TIP]
> **Pont sans fil « Middle-man » :** si vous connectez l'USB du **Teach Pendant** (au lieu du bras), les commandes du navigateur partent en sans-fil via **ESP-NOW (~3,2 ms RTT)** jusqu'à l'Atom, et la vue 3D reflète aussi les mouvements faits directement avec l'IMU ou l'écran tactile.

---

## 4. Barre supérieure & vue 3D

- **Glisser / Molette** sur la scène 3D : pivoter et zoomer autour du robot.
- **Vitesse (`20%` – `200%`)** : ajuste la vitesse globale des mouvements.
- **Vue 480×320** : affiche le panneau de droite aux dimensions exactes d'un écran 4.0" (`MSP4031`).
- **Couple: ON / OFF** : active ou relâche le couple des servos *(attention : maintenez le bras avant de couper le couple)*.
- **STOP** : arrêt d'urgence immédiat.
- **Bandeau de pose** (sous la vue 3D) : coordonnées cartésiennes en temps réel (`X`, `Y`, `Z` en mm et `R`, `P`, `Y` en degrés).

> [!IMPORTANT]
> La limite logicielle **`J3 ≥ -115°`** est appliquée automatiquement pour protéger le connecteur USB-C du M5Stack Atom.

---

## 5. Les 5 onglets de contrôle

### `Joints`
- Choisissez le pas (`1°`, `5°`, `15°`, `30°`) puis déplacez chaque axe `J1` à `J6` avec les boutons ou les sliders.

### `XYZ`
- Choisissez le pas cartésien (`5 mm`, `15 mm`, `30 mm`).
- Utilisez le **D-Pad XY** (`+X`, `-X`, `+Y`, `-Y`), **Hauteur Z** (`+Z Haut`, `-Z Bas`) et le **Poignet (`J6`)** (`-15°` / `+15°`).
- **HOME** ramène le bras en position de repos avec une trajectoire fluide.

### `Séquences`
1. Placez le bras à la position souhaitée.
2. Saisissez un nom (optionnel) et cliquez sur **+ Enregistrer**.
3. Répétez pour chaque waypoint.
4. Utilisez **▶ Lire (1×)**, **∞ Boucle** ou **■ Stop** pour jouer/arrêter la séquence.

### `IMU` (téléopération virtuelle)
- Maintenez **HOLD IMU** (ou la barre **Espace**) et glissez dans le pad central pour déplacer l'effecteur en `X/Y`.
- Le curseur **Inclinaison Z** contrôle le mouvement vertical.

### `Bench` (mesure de fluidité & latence)
- Lancez **▶ Sinusoïde J1-J3** ou **▶ Cercle XYZ**.
- Le panneau affiche en direct :
  - **Fréquence** (Hz),
  - **Latence moy.** (ms),
  - **Erreur RMS** (°),
  - **Saccade** (*jerk*),
  - le graphique **Consigne vs Réel (J1)**.
- Cliquez sur **Sauver Baseline (JSON)** pour enregistrer la trace et comparer vos résultats.

---

## 6. Barre `peri_touchpad` (raccourcis en bas à droite)

Simule les 4 touches capacitives du module `peri_touchpad` :
- **HOME** : retour à la position d'origine.
- **SAVE PT** : enregistre la pose actuelle dans l'onglet `Séquences`.
- **PLAY / PAUSE** : lance ou met en pause la séquence.
- **HOLD IMU** : active/maintient la téléopération IMU.

---

## 7. Dépannage rapide

| Symptôme | Solution |
|---|---|
| `ModuleNotFoundError: No module named 'flask'` / `'serial'` | Installez les dépendances : `pip install flask numpy pyserial`. |
| La scène 3D reste bloquée à `0/7` | Vérifiez votre connexion Internet au 1er lancement (téléchargement des `.dae` depuis GitHub) et rechargez la page. |
| Impossible d'ouvrir le port COM | Fermez tout autre outil utilisant le port (`pio device monitor`, `myStudio`, etc.). |
| Aucun mouvement en mode `USB — Protocole Intellar` | Vérifiez que le bras est alimenté en 12 V (pas seulement USB) et qu'`atom_rt` est flashé ([guide de flash](flashing_guide.md)). |
| Erreur en mode `USB — MechArm 270 (Stock)` | Installez `pymycobot` (`pip install pymycobot`) et sélectionnez le port de la **base** (M5Stack Basic). |
