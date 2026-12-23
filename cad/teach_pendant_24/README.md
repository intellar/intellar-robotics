# TeachPendant24 — boîtier Teach Pendant pour écran TFT 2.4" (portrait)

Remplace `teach_pendant_28` (écran 2.8" endommagé). Généré par `build_teach_pendant_24.py`
(`freecadcmd.exe build_teach_pendant_24.py`), vérifié par `check_fit.py` (composants factices vs pièces, collisions = 0).

| Pièce | Quantité | Notes |
|---|---|---|
| `TeachPendant24_Body` | 1 | 49.0 × 83.9 × 23.5 mm |
| `TeachPendant24_Bezel` | 1 | 49.0 × 83.9 × 7.5 mm, imprimer face avant vers le plateau |
| `TeachPendant24_BattRetainer` | 1 | plaque anti-perforation LiPo |
| `TeachPendant24_ClampIMU` | 1 | bride de maintien peri_imu_chain (2 × vis M2) |

Visserie : 4 × M3×10 (écran), 3 × M2×8 auto-taraudeuses (main_board, dans ses 3 trous de coin), 2 × M2×6 auto-taraudeuses (bride IMU).

## Jeux (correction du 2.8 qui ne fermait pas)
- 0.8 mm par côté autour du PCB écran (le 2.8 n'avait que 0.4 mm au total).
- Le logement du verre est maintenant plus grand que le verre (le 2.8 avait 68.4 mm de logement pour 69.2 mm de verre).
- Profondeur de la poche écran : PCB 1.9 mm + verre/tactile `GLASS_ZONE_D = 4.0` mm. **À ajuster après mesure au pied à coulisse** de l'épaisseur du module.

## Hypothèses à valider
- main_board : vissée par ses **3 trous de coin** (`Pad_e101140`, `Pad_e57635`, `Pad_e57633` de `intellar-engine/hardware/main_board/main_board.kicad_pcb`, pad Ø4 / perçage Ø2.1) sur 3 bossages M2 (Ø5) du boîtier, pilote auto-taraudeur Ø1.6 sur 6 mm. Positions relatives depuis le coin haut-gauche de l'Edge.Cuts (35.306 × 55.88 mm) : (2.668, 2.413), (32.894, 53.086), (2.541, 53.467).
- peri_imu_chain n'a aucun trou de montage : bride plate posée sur le bord libre du PCB (`IMU_CLAMP_XR`, position déduite des pads KiCad).
- main_board posée composants vers l'écran (F.Cu en haut) → les boutons BOOT/RESET ne sont pas accessibles de l'extérieur.
- IMU orientée comme sur le PCB (axes inchangés), sous l'adaptateur `peri_ecran_touch`.
