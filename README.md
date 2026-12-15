# Détecteur de passage directionnel (STM32 + capteur ToF)

Compteur de passages sans contact. Un capteur de distance VL53L5CX observe une zone et le programme détecte si la personne passe de gauche à droite (+1) ou de droite à gauche (−1).

Mini-projet d'électronique de 1re année à l'ENSEA, réalisé à trois de février à mai 2026 et encadré par M. Laurent Monchal.

!\[Compteur affiché dans Tera Term](docs/images/demo-tera-term.jpg)

*Essai sur Nucleo : 3 passages dans chaque sens, donc un compteur global à 0.*

## Équipe

* Maxime BAKARY-GANDO
* Matthias DOUHAIRET
* Rami JOUINI

**Ma contribution (Rami JOUINI) :** logiciel embarqué en C avec la calibration, la détection directionnelle et l'affichage série et aide à la conception du pcb sur kikad.

## Fonctionnement

Le capteur mesure une grille de 4×4 distances, à une fréquence réglée sur 15 Hz. La grille est coupée en deux moitiés, gauche et droite, et le programme calcule la distance moyenne de chaque moitié.

```mermaid
stateDiagram-v2
    \\\[\\\*] --> REPOS
    REPOS --> VENANT\\\_DE\\\_GAUCHE : gauche détectée en premier
    REPOS --> VENANT\\\_DE\\\_DROITE : droite détectée en premier
    VENANT\\\_DE\\\_GAUCHE --> REPOS : les deux côtés vus, +1
    VENANT\\\_DE\\\_DROITE --> REPOS : les deux côtés vus, −1
    VENANT\\\_DE\\\_GAUCHE --> REPOS : un seul côté vu, ignoré
    VENANT\\\_DE\\\_DROITE --> REPOS : un seul côté vu, ignoré
```

Le passage est validé après 3 mesures de suite sans détection.

**Calibration.** Un appui sur le bouton bleu lance 30 mesures du fond. Le programme en tire la distance de référence et le bruit, puis il adapte le seuil :

```
marge = max(bruit + 100 mm, 120 mm)
seuil = référence − marge
```

Pendant l'essai ci-dessus : référence 1569 mm, bruit 81 mm, marge 181 mm, donc un seuil à 1388 mm.

## Matériel de la démo

|Élément|Référence|
|-|-|
|Carte|Nucleo-L476RG|
|Capteur ToF|VL53L5CX, shield 53L5A1 (I²C)|
|Bouton de calibration|B1 (PC13)|
|LED de détection|LD2|
|Affichage|Port série 115200 bauds (Tera Term)|

## Carte électronique

Le groupe a aussi conçu une carte autonome sous KiCad, en 2 couches et de 100 × 62,5 mm. Elle regroupe un STM32G431K8T6, une EEPROM M24M01, un régulateur 3,3 V et des connecteurs pour le capteur et un écran OLED.

!\[Rendu 3D du PCB](docs/images/pcb-3d.png)

|Schéma|Routage|
|-|-|
|!\[Schéma](docs/images/schema-kicad.png)|!\[Routage](docs/images/pcb-routage.png)|

*Ces images montrent une version de travail, pas la version finale envoyée en fabrication.*

## Lancer le projet

1. Ouvrir STM32CubeIDE puis `File > Import > Existing Projects into Workspace`.
2. Choisir le dossier `firmware`.
3. Compiler et flasher la Nucleo-L476RG.
4. Ouvrir Tera Term à 115200 bauds.
5. Dégager la zone puis appuyer sur le bouton bleu pour calibrer.

Touches : `s` affiche le signal et la lumière ambiante, `c` efface l'écran.

## Organisation du dépôt

```
firmware/               projet STM32CubeIDE
  TOF/App/app\\\_tof.c     code principal du compteur
  Drivers/              bibliothèques ST
docs/                   schéma, images et stratégie de tests
```

## Limites et améliorations

* La démo tourne sur la Nucleo. La carte fabriquée n'a pas pu être programmée à cause d'une erreur sur la liaison SWD.
* L'écran OLED et l'EEPROM ne sont pas gérés par le code de ce dépôt. Le compteur repart de zéro à chaque redémarrage.
* Les essais sont peu nombreux : 3 passages dans chaque sens.
* Deux personnes qui passent en même temps peuvent être comptées comme une seule.

La méthode prévue pour valider la carte est décrite dans la [stratégie de tests](docs/strategie-de-tests.pdf).

## Crédits

Le projet part de l'exemple *53L5A1 Simple Ranging* du pack X-CUBE-TOF1 3.4.3 de STMicroelectronics. Les fichiers de ST gardent leurs licences d'origine, présentes dans `firmware/Drivers`.

