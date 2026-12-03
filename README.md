# Attitude

[demo.webm](https://github.com/user-attachments/assets/54a7d519-1924-42a5-9d52-567fd134a13f)

Orientation 3D d'une STM32F3 Discovery sous Zephyr, affichée en direct dans le navigateur.

La carte fusionne le gyroscope (I3G4250D), l'accéléromètre et le magnétomètre (LSM303AGR) avec un
filtre complémentaire de Mahony à 100 Hz. Elle envoie le quaternion par le port série du ST-LINK, et la
page web le lit par Web Serial pour faire tourner un modèle 3D de la carte.

## Prérequis

- Une STM32F3 Discovery révision E et un câble USB sur le connecteur ST-LINK.
- Zephyr avec la correction du pilote du gyroscope ([#128105](https://github.com/zephyrproject-rtos/zephyr/pull/128105)), son SDK, OpenOCD.
- Un navigateur avec Web Serial (testé sous Firefox, fonctionne aussi sous Chromium).

## Compiler et flasher

```
west build -b stm32f3_disco@E -d build/disco .
west flash -d build/disco --runner openocd
```

## Lancer la démo

Ouvrir `web/index.html`, cliquer sur « Connecter la carte » et choisir le port du ST-LINK.
Le cap est recentré à la connexion; « Recentrer le cap » le remet à zéro.

## Mesures

Sur la carte:

- Boucle à 100,0 Hz (10 ms), 97 % des périodes à 10,0 ms et de rares écarts de 5 ms; le filtre prend 28 µs par itération.
- Cap de la carte immobile, loin de l'ordinateur: 2,9° de dérive en 10 minutes, dont 2,6° dans les 20 premières secondes.

## Tests

Le filtre est testé sans la carte, sur PC et sur un Cortex-M émulé:

```
west twister -T tests/fusion -p native_sim/native/64 -p qemu_cortex_m3 -O build/twister-out
```

## Organisation

- `src/fusion.c`: filtre de Mahony, `src/quat.c`: API de quaternions et vecteurs
- `src/main.c`: lecture des capteurs, changement d'axes vers le repère de la carte, envoi sur le port série
- `web/index.html`: page 3D (three.js)
- `tests/fusion/`: tests ztest du filtre

## Licence

Apache-2.0, voir `LICENSE`. `src/main.c` part de l'exemple Zephyr de Jonathan Hahn, sous la même licence.
