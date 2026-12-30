# ZTM KontrolEQ8

EQ paramétrique **dynamique 8 points Mid/Side** avec analyseur de spectre en temps réel, en plugin **CLAP** pour
**Melodee 1.1.0** sur **Akai MPC Sample** (Linux aarch64). Dérivé de TouchEQ 8 (MIT, GreasyCratez).

![EQ](docs/screenshots/k1_keyboard.png)

## Commandes

| Commande | Action |
|---|---|
| **+ / −** | choisir le point de l'EQ (1 à 8, en boucle) |
| **Molette crantée** | changer de page (6 pages, en boucle) |
| **Bouton poussoir** | page suivante |
| **SHIFT (maintenu)** | affiche la page FILTER, quelle que soit la page choisie |
| **K1 K2 K3** | les 3 paramètres de la page |

| Page | K1 | K2 | K3 |
|---|---|---|---|
| 1 **EQ** | Fréquence | Gain (**−60 à +15 dB**) | Q (largeur) |
| 2 **FILTER** | Actif / Inactif | Type | Full (Mid+Side) / Mid / Side |
| 3 **DYNAMIC 1** | Dynamique Off / On (**Off par défaut**) | **SC Source** : Self ou Sidechain (**Sidechain par défaut**) | **Key Band** : Auto (Band pour Self, Wide pour le sidechain), Band (la clé est filtrée sur la fréquence et la largeur du point) ou Wide (la clé entière) |
| 4 **DYNAMIC 2** | Gain dynamique (**−60 à +30 dB**, **0 dB par défaut**) | Seuil (−60 à 0 dB, −30 par défaut) | Release (10 ms à 1 s, 120 ms par défaut) |
| 5 **SIDECHAIN** | **Key** (avec le patch ; sinon `WHEEL >`, voir [Choisir la source](#choisir-la-source)) | Key Gain (±24 dB, gain sur la clé) | Listen (on : on entend la clé au lieu du son) |
| 6 **OUT** | Output (±15 dB) | Spectre on/off | Vitesse du spectre (Slow / Normal / Fast) |

Types de filtre : HP 48, **HP 24**, HP 12, Low Shelf, Bell, High Shelf, Notch, Band Pass, LP 12, **LP 24**, LP 48.
Par défaut les points **1, 4, 6 et 8** sont actifs, l'EQ est à plat. Quand le type n'a pas de gain (HP, LP, Notch,
Band Pass), K2 est libre et affiche `--` ; ces types ne peuvent pas être dynamiques (pages 3 et 4 libres).

## EQ dynamique (sidechain fréquentiel)

Chaque point peut être modulé par un signal de commande (la « clé »), uniquement pour les types Bell et Shelf :

1. la clé passe dans un filtre passe-bande réglé sur la **fréquence et la largeur du point** : seul ce qui se passe
   dans la zone du point compte (sidechain fréquentiel) ;
2. un suiveur de crête (attaque 1,5 ms, release réglable) mesure son niveau ;
3. au-dessus du **seuil**, la modulation monte progressivement et atteint 100 % 12 dB plus haut ;
4. le gain du point devient **gain réglé + gain dynamique × modulation**. Gain dynamique négatif = le point
   s'abaisse quand la clé est forte (de-esser, ducking fréquentiel), positif = il s'ouvre.

Réglé sur Off, un point dynamique ne coûte rien. Le gain d'un point, dynamique comprise, va de **−60 dB** à +30 dB ;
l'échelle en dB de l'écran s'ouvre d'elle-même (±18 dB, puis jusqu'à −36 ou −60 dB, et +36 dB) quand un point peut
l'atteindre, dynamique comprise : elle suit les réglages, pas le son.

## EQ dynamique : la clé (sidechain)

Chaque point dynamique réagit à une **clé** (réglée sur DYNAMIC 1) :

* **SC Source = Self** : le signal entrant du plugin lui-même (EQ dynamique classique, sans rien d'autre).
* **SC Source = Sidechain** : le son que **Melodee joue dans la seconde entrée audio du plugin**. Tous les points
  réglés sur *Sidechain* écoutent ce même son, chacun à sa façon (*Key Band*).
* **Key Band** : *Band* filtre la clé sur la fréquence et la largeur du point (le point ne réagit qu'à ce qui se passe
  dans sa zone), *Wide* prend la clé entière. *Auto* (par défaut) choisit seul : *Band* avec *Self*, *Wide* avec le
  sidechain. Pourquoi : un kick (grave) filtré sur un point à 800 Hz ne donne presque rien ; pris entier, il fait
  réagir le point.

### Les sources que Melodee offre pour le sidechain

C'est la page **SIDECHAIN** de l'effet dans Melodee, avec **K1 = KEY** : **Off**, **Track 1 à 16**, **Bus A à D**
(21 positions). C'est le son de la piste ou du bus, à son niveau et après ses propres effets, comme la clé d'un
compresseur. Une piste ne peut pas servir de clé à son propre effet (elle revient à Off). Melodee connaît aussi les
sous-mix comme clé dans son moteur, mais sa page ne les propose pas encore.

### Choisir la source

* **Avec Melodee 1.1.0 tel quel**, un plugin ne peut pas écrire la clé. Elle se choisit sur la ligne SIDECHAIN de
  Melodee, à **un cran de molette** du plugin :
  1. depuis la page pleine du plugin, **B3 (FX)** : retour à la chaîne d'effets (chaîne d'entrée : **B1**) ;
  2. **molette, 1 cran à droite** : page SIDECHAIN, **K1 = KEY** (si K1 n'accroche pas, le tourner jusqu'à la valeur
     actuelle) ;
  3. **molette, 1 cran à gauche**, puis **poussoir** : retour sur la page pleine du plugin.

  Le plugin ne déclare à Melodee qu'une seule ligne de paramètres (Output, Key Gain, Listen) au lieu de 34. En
  contrepartie, si les écrans de plugins sont désactivés dans Melodee, seuls ces trois réglages sont accessibles.
* **Avec le patch de Melodee** (`melodee-patches/`, petit, à demander au créateur ou à appliquer à ses sources) : la
  page **SIDECHAIN du plugin** (page 5, K1 **Key**) propose les 21 mêmes sources et **règle la clé de l'effet dans
  Melodee**, qui reste la même que sur sa page SIDECHAIN (les deux montrent le même choix, enregistré dans le
  projet). Le plugin ne dit rien à Melodee tant que vous n'avez pas touché à *Key*, pour ne pas écraser un réglage
  fait sur la page de Melodee.

### Vérifier que la clé arrive

* Le voyant **KEY IN** (en haut du graphique) montre le niveau du son reçu sur l'entrée sidechain, avant tout
  filtrage. S'il reste vide, rien n'arrive : la clé de l'effet est sur Off dans Melodee, ou la piste est muette.
* Le plugin affiche **NO KEY: B3 + WHEEL** (dans la chaîne : **NO KEY: TURN WHEEL** ; avec le patch : **NO KEY:
  SIDECHAIN PAGE**) en orange quand Melodee ne met aucun son sur l'entrée.
* **Listen** (page 5, K3) fait entendre la clé à la place du son : on sait ce que reçoit le plugin.
* **Key Gain** (page 5, K2) relève ou baisse la clé avant les points (une clé trop faible ne passe pas le seuil).
* Il faut aussi que le point soit **actif**, en type **Bell ou Shelf**, avec la dynamique **On** et un **gain
  dynamique différent de 0 dB** (page 4, K1) : à 0 dB rien ne bouge, et l'écran le rappelle.

### Fonctionnement

1. la clé (réglée de gain) passe, selon *Key Band*, par un filtre passe-bande sur la fréquence et la largeur du point ;
2. un suiveur de crête (attaque 1,5 ms, release réglable) mesure son niveau ;
3. au-dessus du **seuil**, la modulation monte progressivement et atteint 100 % 12 dB plus haut ;
4. le gain du point devient **gain réglé + gain dynamique × modulation**. Gain dynamique négatif = le point
   s'abaisse quand la clé est forte (de-esser, ducking fréquentiel), positif = il s'ouvre.

Réglé sur Off, un point dynamique ne coûte rien. Le gain d'un point, dynamique comprise, va de **−60 dB** à +30 dB ;
l'échelle en dB de l'écran s'ouvre d'elle-même (±18 dB, puis jusqu'à −36 ou −60 dB, et +36 dB) quand un point peut
l'atteindre, dynamique comprise : elle suit les réglages, pas le son.

### La modulation à l'écran

* la courbe blanche (Mid) / vert clair (Side) est la courbe **en direct**, modulation comprise ; la courbe réglée
  reste en fin trait fantôme ;
* la zone entre les deux est remplie dans la couleur du point dynamique le plus proche ;
* chaque point dynamique porte une **barre verticale** de son gain réglé jusqu'à sa position réelle, avec une
  poignée blanche ;
* sur les pastilles 1 à 8 : un point et un petit indicateur d'activité de la modulation ;
* en haut à gauche du graphe : la source (`KEY SELF`, `KEY SIDECHAIN`, `NO KEY…` ou le rappel `DYN GAIN IS 0`), un indicateur du niveau de la
  clé avec le trait blanc du seuil, et le gain ajouté à l'instant (`-12.0 dB`) ;
* page 4 : un trait blanc sur les barres de K1 (gain dynamique actuel) et K2 (niveau de la clé contre le seuil).

![dynamique](docs/screenshots/d2_dynamic_page1.png)
![dynamique 2](docs/screenshots/d3_dynamic_page2.png)

## Interface

* Spectre FFT (4096 points) en fond, **mesuré après l'EQ**. Couleurs : **Sub** rouge (< 60 Hz), **Bass** orange
  foncé (60-250 Hz), **Low mid** jaune foncé (250 Hz-2 kHz), **High mid** rose (2-6 kHz), **High** bleu ciel clair
  (6-12 kHz), **Air** blanc (> 12 kHz).
* **Mini-clavier** au pied du spectre, sur le même axe de fréquences : une case par demi-ton, touches blanches
  claires et touches noires sombres et plus courtes. La note la plus proche de chaque point actif **s'allume dans la
  couleur du point** et son nom est écrit juste au-dessus (`D1` pour 36,71 Hz, `A4` pour 440 Hz). Le nom du point
  choisi indique l'écart en cents (`A4 +21c`). Les étiquettes qui se chevauchent se placent sur une seconde rangée.
* Courbe EQ **blanche** = chemin Mid, **vert clair** = chemin Side (visible dès qu'un point traite Mid et Side
  différemment). Les points en Mid ou Side seul portent un `M` ou un `S`.
* Paramètres en grandes cases colorées, police Barlow Semi Condensed. Titre : **ZTM** (jaune) **KontrolEQ8** (blanc).

## Presets

Tout l'état (102 paramètres, point et page choisis) est enregistré via l'extension `state` de CLAP : les presets et
projets de Melodee le sauvegardent et le rechargent. Les presets des versions précédentes sont convertis au
chargement (les numéros de type de filtre ont changé avec l'arrivée des HP 24 / LP 24).

## Compiler sur GitHub

1. Poussez ce dossier sur la branche `main` d'un dépôt GitHub.
2. Onglet **Actions** → workflow **Build ZTM KontrolEQ8** (il démarre à chaque push, ou **Run workflow**).
3. Artefacts :
   * **ZTM KontrolEQ8** : le dossier `ZTM KontrolEQ8/` contenant `ZTM KontrolEQ8.clap`, à copier tel quel dans
     `Melodee/Plugins/` sur la carte ;
   * **ZTM-KontrolEQ8-screens** : captures d'écran générées en chargeant réellement le plugin (le job `checks`
     lance aussi les tests du moteur).

## Compiler en local

```sh
git clone --depth 1 --branch 1.2.2 https://github.com/free-audio/clap third_party/clap
cmake -B build-aarch64 -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_SYSTEM_NAME=Linux \
      -DCMAKE_SYSTEM_PROCESSOR=aarch64 -DCMAKE_CXX_COMPILER=aarch64-linux-gnu-g++
cmake --build build-aarch64

# tests + captures sur PC
g++ -std=c++17 -O2 tests/dsp_test.cpp -o build/dsp_test && ./build/dsp_test
g++ -std=c++17 -O2 -fPIC -shared -Isrc -Ithird_party/clap/include src/kontroleq_clap.cpp -o build/ztm.clap -pthread
g++ -std=c++17 -O2 -Ithird_party/clap/include tools/render.cpp -o build/render -ldl -pthread
mkdir -p build/shots && ./build/render ./build/ztm.clap build/shots
```

## Contenu

| Fichier | Rôle |
|---|---|
| `src/kontroleq_clap.cpp` | plugin CLAP : paramètres, état, ports audio, écran Melodee, thread d'analyse |
| `src/kontroleq_engine.h` | moteur : filtres SVF, Mid/Side, dynamique par point, courbe, analyseur FFT Mid/Side |
| `src/kq_gfx.h`, `src/kq_font_data.h` | dessin anti-aliasé et police (régénérer avec `tools/gen_font.py`) |
| `src/sample_screen.h` | en-tête de l'écran Melodee (SDK) |
| `tools/render.cpp` | hôte de test : joue du son (et un sidechain), pilote l'écran, écrit des PNG |
| `tests/dsp_test.cpp` | tests du moteur (filtres, Mid/Side, dynamique, analyseur) |

Identifiants de paramètres (figés, on n'ajoute qu'à la fin) : `point*6 + {Actif, Type, M/S, Fréq, Gain, Q}`
(0-47), 48 Output, 49 Spectre, 50 Vitesse, puis `51 + point*6 + {Dynamique, SC Source, Key Band, Gain dyn., Seuil, Release}`, puis 99 Key, 100 Key Gain, 101 Listen.

Licence MIT. Police Barlow Semi Condensed : SIL Open Font License (`tools/fonts/OFL.txt`).
