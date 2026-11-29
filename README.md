# FPV MotorTest — Universal Betaflight Motor Diagnostic Tool

[![Python](https://img.shields.io/badge/Python-3.10%2B-blue.svg)](#installation-développeur--linux--macos)
[![Betaflight](https://img.shields.io/badge/Betaflight-MSP%20v1-orange.svg)](#architecture--sécurité-matérielle)
[![Drones](https://img.shields.io/badge/Drones-1S%20to%206S%20Quad%20X-green.svg)](#profils-de-drones-supportés)
[![Languages](https://img.shields.io/badge/UI-Français%20%7C%20English-purple.svg)](#fonctionnalités-principales)

**FPV MotorTest** est un outil de diagnostic moteur **universel, autonome et sécurisé** pour tout drone FPV sous **Betaflight** (du TinyWhoop 1S au 5" Freestyle / 7" Long Range 6S).  
Il permet de **tester, comparer et diagnostiquer l'état mécanique et électrique de chaque moteur** sur banc (sans hélices) via le protocole **MSP v1**, sans **jamais** modifier la configuration de votre carte de vol.

---

## Pourquoi cet outil ?

Après un crash (boue, herbe, béton, branche), un moteur peut sembler tourner à l'œil nu tout en causant :
- du *jello* / des vibrations haute fréquence qui saturent le gyro,
- une surconsommation qui chauffe l'ESC et réduit l'autonomie,
- des micro-coupures DShot ou des désynchronisations en vol.

**FPV MotorTest** mesure automatiquement les vibrations 3 axes du gyroscope (`MSP_RAW_IMU`), la consommation (`MSP_ANALOG`), le RPM / erreurs DShot / température ESC (`MSP_MOTOR_TELEMETRY`) et vous donne un **verdict clair, chiffré et actionnable**.

---

## Profils de drones supportés

L'application détecte automatiquement le nombre de cellules LiPo (**1S à 6S**) et adapte ses paliers, ses seuils de courant et ses seuils de vibration selon le profil choisi :

| Profil | Drones typiques | Batterie | Paliers (Démarrage / Bas / Mi) | Seuil courant coupure |
| :--- | :--- | :---: | :---: | :---: |
| **TinyWhoop 1S** | 65–85 mm (Air65, Air75, Meteor75…) | 1S (`3.50–4.40 V`) | `1100` / `1200` / `1450` | `14 A` (`4.5 A` au démarrage) |
| **Toothpick / Cinewhoop 2S–3S** | 2"–3.5" (1103–1404) | 2S–3S (`3.50–4.40 V/cell`) | `1090` / `1180` / `1400` | `18 A` (`6.0 A` au démarrage) |
| **Freestyle / Long Range 4S–6S** | 4"–7" (2207, 2306, 2806.5…) | 4S–6S (`3.50–4.40 V/cell`) | `1080` / `1150` / `1320` | `25 A` (`8.0 A` au démarrage) |

> **Note de sécurité :** Même pour les gros moteurs, **aucun palier ne dépasse jamais `1500` (50 % à vide) ni `3.0 s`**, afin de ne pas détruire les roulements ni surchauffer les bobinages sans charge d'hélice.

---

## Fonctionnalités principales

- **Prêt à l'emploi sous Windows (`FPV_MotorTest.exe`)** : aucune installation Python requise, toutes les dépendances sont embarquées.
- **Interface intuitive & bilingue (`Français / English`)** : changement de langue instantané par drapeaux en haut à droite, défilement fluide sur toute la page.
- **Vue Quad X & Auto-détection intelligente** :
  - Aucun moteur coché par défaut pour éviter les erreurs.
  - Bouton **Auto-détecter moteurs branchés** (utilise le RPM DShot bidirectionnel si disponible, ou le gyro sinon) : idéal même si vous ne testez que 1 ou 2 moteurs montés sur le châssis.
- **Graphes en temps réel** : tracé en direct de la **Vibration Gyro RMS (LSB)** et du **Courant (A)** pendant chaque palier.
- **Tests multi-passes (`+ RELANCER & MOYENNER`)** : lancez une 2e ou 3e passe sur la même configuration pour obtenir une **moyenne fiable** et vérifier la **répétabilité (`σ`)** d'un défaut.
- **Identification physique (`Faire biper Mx`)** : depuis le rapport interactif, faites pulser doucement un moteur précis pour le repérer immédiatement sur le châssis.
- **Rapports automatiques (`reports/`)** : export **HTML visuel** (avec barres comparatives et cartes détaillées) + **CSV** horodaté, automatiquement ignorés par Git (`.gitignore`).

---

## Utilisation rapide (Windows — Grand Public)

1. Téléchargez le dossier / la Release ZIP et décompressez-la.
2. **RETIREZ TOUTES LES HÉLICES** du drone et posez-le sur une surface stable, souple ou refroidissante.
3. **Fermez Betaflight Configurator** (le port USB ne doit pas être occupé).
4. Branchez le drone en **USB**, puis connectez votre **batterie LiPo** (`>= 3.50 V/cell`).
5. Double-cliquez sur **`FPV_MotorTest.exe`**.
6. Choisissez votre **profil drone**, cochez les moteurs (ou cliquez sur **Auto-détecter**), cochez les 4 cases de sécurité, tapez **`OUI`** (ou `YES`) et cliquez sur **LANCER LE DIAGNOSTIC**.

---

## Installation développeur (Windows / Linux / macOS)

```bash
git clone https://github.com/<votre-compte>/fpv-motortest.git
cd fpv-motortest
pip install -r requirements.txt

# Lancer l'interface graphique
python motortest.py --gui

# Lancer en mode terminal (CLI)
python motortest.py --cli --profile whoop_1s --lang fr
```

Lancer les tests unitaires (aucun drone requis) :
```bash
python -m unittest -v test_motortest.py
```

---

## Comment interpréter le rapport ?

- **Score Santé (`/100`) & Verdict** :
  - **`SAIN` (`85–100`)** : moteur fluide, équilibré et apte au vol.
  - **`À SURVEILLER` (`55–84`)** : légère anomalie (nettoyage roulement, vis à vérifier, début d'usure).
  - **`VIBRATION ANORMALE / ROULEMENT SUSPECT` (`< 55`)** : ne pas voler avant inspection/remplacement.
- **RMS Bas régime vs Mi-régime** :
  - *Vibration forte à bas régime qui diminue à mi-régime* → **Résonance normale du châssis** (courant sur les TinyWhoops en plastique).
  - *Vibration qui augmente fortement à mi-régime* → **Axe voilé ou cloche déformée** (balourd mécanique).
- **Facteur de crête (`crest >= 4.2`)** : pics impulsionnels caractéristiques de **boue/sable dans les billes** ou d'un aimant qui frotte.
- **Rendement (`RPM/W`) & Courant** : un moteur qui consomme plus de courant tout en tournant moins vite subit un **frein mécanique** (roulement grippé) ou un **défaut de bobinage**.
- **Erreurs DShot (`%`)** : si `> 1 %`, vérifiez les 3 fils moteur, la prise JST ou les soudures sur l'ESC.

---

## Architecture & Sécurité matérielle

1. **Liste blanche MSP v1 stricte** : seules les requêtes de lecture (`MSP_API_VERSION`, `MSP_FC_VARIANT`, `MSP_RAW_IMU`, `MSP_ANALOG`, `MSP_MOTOR_TELEMETRY`) et `MSP_SET_MOTOR` (`214`) sont autorisées. Aucune écriture EEPROM, aucun reboot, aucun mode CLI/DFU.
2. **Plafonds codés en dur** : `MAX_THROTTLE_SAFE = 1500` et `MAX_STAGE_DURATION_SAFE = 3.0 s` vérifiés avant chaque envoi de trame.
3. **Watchdog temps réel (~40 Hz)** : coupure immédiate si moteur bloqué au démarrage, balourd critique à bas régime, chute de tension `< 3.35 V/cell`, surintensité, surchauffe ESC (`>= 85 °C`) ou perte de synchro DShot (`> 20 %`).
4. **Arrêt d'urgence garanti** : bloc `try...except...finally`, interception `SIGINT`/`SIGTERM`, bouton rouge et raccourcis `Espace` / `Échap` envoyant `4x [1000, 1000, 1000, 1000]` avant fermeture du port.

---

## Dépannage rapide (FAQ)

- **Aucun port USB détecté** : fermez Betaflight Configurator, vérifiez que le câble USB transporte les données (pas un câble de charge uniquement) et installez les pilotes STM32 VCP si besoin.
- **`ESC : N/D`** : normal sur les ESC 1S Bluejay / BLHeli_S qui n'ont pas de capteur de température matériel. La télémétrie RPM et erreurs DShot reste active si le DShot bidirectionnel est activé dans Betaflight.
- **La tension batterie est refusée** : vérifiez que la LiPo est bien branchée et chargée à au moins `3.50 V` par cellule.
