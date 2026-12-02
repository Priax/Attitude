# Attitude: plan

## But
En moins de 10 secondes, la démo montre que la carte connaît son orientation en 3D: je la penche, le modèle 3D à l'écran suit.

## Matériel
STM32F3 Discovery révision E seule (gyro I3G4250D, accéléro et magnéto LSM303AGR), sous Zephyr. Données envoyées au PC par l'USB USER, affichées par une page web (Web Serial).

## Étapes
1. Filtre de fusion en C pur, testé sur PC avec des données inventées (sans la carte).
2. Lecture des capteurs sous Zephyr, sur la carte.
3. Envoi USB et page 3D.
4. Étalonnage du magnétomètre: erreur fixe en temps réel, déformation hors ligne d'abord.
5. Mesures et vidéo de démo.

## Mesures
- Fréquence d'échantillonnage et gigue (compteur de cycles DWT).
- Dérive du cap, carte immobile.
- Précision: erreur après un tour complet, angles de 90°. Pas de référence absolue.

## Hors périmètre
- Wi-Fi.
- Flipper Zero.

## Contributions upstream
À voir en chemin.
