# ImpactSim

[English](README.md) · **Français**

Simulation open source de chocs de véhicules, en C++23 avec modules : quatre méthodes de calcul, des mannequins
articulés, un rendu Vulkan et une interface servie par [WebFront](https://github.com/BareNative/WebFront).

![L'interface d'ImpactSim pendant un choc entre une berline et un SUV, en lignes cachées, en déformation plastique puis aux rayons X](docs/interface.fr.gif)

*L'interface complète : une berline contre un SUV à 50 km/h chacun, par éléments finis explicites. Le choc est rejoué en
lignes cachées, en déformation plastique, puis aux rayons X, où l'on voit les mannequins et leurs airbags.*

> **Outil pédagogique.** Les modèles sont simplifiés et n'ont été validés contre aucun essai réel. Les résultats donnent
> des ordres de grandeur et des tendances ; ils ne doivent servir à aucune décision de conception ou de sécurité.

## Présentation

ImpactSim montre ce qui se passe pendant le dixième de seconde d'un choc : comment une caisse s'écrase, où part
l'énergie, ce que subissent les occupants. Le programme tient en un exécutable, sans installation ni dépendance à
l'exécution autre qu'un pilote Vulkan, et s'adresse à l'enseignement, à la vulgarisation et à la curiosité.

- **Un essai en quelques clics** : sept configurations d'essai, dont deux véhicules l'un contre l'autre, quatre véhicules, la vitesse, le recouvrement, les
  occupants et leurs retenues.
- **Quatre méthodes de calcul** sur le même scénario, des éléments finis explicites au modèle à trois masses, pour
  comparer ce que chacune voit et ce qu'elle coûte.
- **Des mannequins articulés** de type Hybrid III, adultes et enfants, sur quatre places, ceinturés ou non, avec
  airbags, et les critères lésionnels des essais réglementaires.
- **Des vitres qui se brisent**, des ouvertures par lesquelles un mannequin peut sortir, et des véhicules que l'on peut
  tourner ou dont on peut relever le nez, pour que l'un passe au-dessus de l'autre.
- **Huit vues** à la manière des outils du métier, du fil de fer aux cartes de contrainte et au rendu texturé et ombré.
- **Une lecture libre** : du temps réel au 1/200, avec un curseur qui se déplace sur toute la durée du choc.
- **Une fenêtre native** sous Linux, Windows et macOS, ou le navigateur sur demande.

Le tout est écrit en C++23 avec modules, sans bibliothèque tierce hors WebFront pour l'interface et les en-têtes
Vulkan ; les encodeurs d'images, les filtres de mesure, les solveurs et les tests sont dans le dépôt.

## Utiliser

```sh
build/release/bin/impactsim            # l'interface, dans sa fenêtre
build/release/bin/impactsim --browser  # ou dans le navigateur du système
build/release/bin/impactsim run --scenario offsetDeformable --solver finiteElement --csv mesures.csv
build/release/bin/impactsim render --time 0.09 --mode realistic --png choc.png
```

Dans l'interface :

- **Essai** : sept configurations (frontal pleine largeur, frontal décalé contre barrière déformable, faible
  recouvrement, poteau frontal, poteau latéral, mur oblique, deux véhicules face à face), quatre véhicules, quatre méthodes de
  calcul, vitesse, recouvrement, azimut et élévation de chaque véhicule, durée, taille de maille, et quatre places :
  conducteur, passager et deux places arrière, chacune avec ou sans ceinture et airbag, et pour toutes sauf celle du
  conducteur le choix d'un mannequin adulte ou enfant.
- **Lecture** : du temps réel au 1/200, en boucle ou non ; le curseur de temps se déplace librement sur l'impulsion de
  décélération, y compris pendant le calcul, dans la partie déjà calculée. Espace, flèches (1 ms, 10 ms avec Maj),
  Début et Fin au clavier.
- **Vues** : fil de fer, lignes cachées, ombré, déformation plastique, contrainte de von Mises, déplacement, rayons X,
  réaliste (touches 1 à 8). Glisser pour tourner, Maj ou bouton droit pour déplacer, molette ou pincement pour
  approcher.
- **Résultats** : mesures de l'essai, courbes synchronisées avec le curseur (un clic y déplace le temps), bilan
  d'énergie, critères lésionnels de chaque mannequin face à leurs limites.

L'interface est en français et en anglais, en thème sombre ou clair, et se replie en panneaux superposés sur un écran
étroit. Les images sont dessinées par le moteur et envoyées en JPEG ; leur définition baisse pendant un mouvement quand la
machine dessine lentement (pilote logiciel) et remonte à l'arrêt.

## Construire

Il faut CMake 4.2 ou plus récent, Ninja, et un compilateur qui connaît les modules C++23 et `import std;` :
GCC 16.1, Clang 20 avec libc++ (sous macOS, le LLVM de Homebrew), ou MSVC 19.40.

```sh
cmake --preset release
cmake --build build/release
ctest --test-dir build/release --output-on-failure
```

[cppmcache](https://github.com/ambroise-leclerc/cppmcache), le cache de compilation qui comprend les modules C++, est
utilisé comme lanceur du compilateur : celui de la machine s'il est installé, sinon la version épinglée, téléchargée et
vérifiée par son SHA-256. `-DIMPACTSIM_ENABLE_CACHE=OFF` compile sans cache.

## Organisation

| Répertoire | Contenu |
| --- | --- |
| `src/core` | module `impactsim.core` : algèbre, filtres SAE J211 et critères lésionnels, encodeurs PNG et JPEG |
| `src/model` | module `impactsim.model` : matériaux, véhicules générés à partir de leurs cotes, obstacles, scénarios d'essai |
| `src/physics` | module `impactsim.physics` : les quatre solveurs, le contact, la conduite d'une simulation et ses mesures |
| `src/occupant` | module `impactsim.occupant` : mannequins articulés, ceintures, airbags, critères lésionnels |
| `src/render` | module `impactsim.render` : rendu Vulkan hors écran, huit vues |
| `shaders` | sources GLSL ; le SPIR-V compilé est versionné (`src/render/Shaders.inc`) |
| `src/app` | l'exécutable `impactsim` : ligne de commande, moteur de l'interface (`Backend`), hôte WebFront (`Host.cpp`) |
| `ui` | l'interface : HTML, CSS et JavaScript sans dépendance ni étape de construction, embarqués dans l'exécutable |
| `tests` | suites de tests, sans bibliothèque tierce |
| `tools` | compilation des shaders, animations |
| `cmake` | `import std;`, cache de compilation, avertissements |

## Méthodes de calcul

Quatre méthodes simulent le même scénario, au choix :

| Méthode | Principe | Usage |
| --- | --- | --- |
| Éléments finis explicites | coques minces : membrane à déformation constante en grands déplacements, plasticité de von Mises en contraintes planes, charnières de flexion à moment plastique, rupture fragile des vitrages | la référence du projet |
| Masses-liaisons | réseau 3D de masses reliées par des barres élastoplastiques | plus rapide, moins fidèle en flexion |
| Dynamique par positions (XPBD) | contraintes de distance résolues sur les positions, inconditionnellement stable | aperçu rapide |
| Paramètres concentrés | trois masses et des ressorts d'écrasement à plateau, d'après Kamal (1970) | impulsion de décélération en une fraction de seconde |

Le contact couvre le sol, les obstacles rigides, la barrière déformable en nid d'abeille (écrasement cellule par cellule) et
l'auto-contact de la structure. Les mesures suivent la pratique des essais : accélération filtrée CFC 60 (SAE J211),
écrasement dynamique, effort sur la barrière, bilan d'énergie.

```sh
build/release/bin/impactsim run --scenario offsetDeformable --solver finiteElement --csv essai.csv --obj final.obj
```

Limites à connaître : les véhicules sont des modèles génériques construits à partir de leurs cotes, pas des modèles validés
sur essais. Le pas de temps explicite est tenu par une redistribution de masse (de l'ordre de 10 % de la masse déplacée entre
nœuds, la masse totale étant conservée), affichée à chaque calcul. Le bilan d'énergie affiché mesure la plus forte baisse de
l'énergie dissipée, qui ne devrait jamais décroître. ImpactSim sert à comprendre et à montrer, pas à homologuer.

## Véhicules

Les véhicules sont générés à partir de leurs cotes : une caisse en coques, des longerons et leurs absorbeurs, une
traverse de pare-chocs, un tablier, un groupe motopropulseur, quatre roues, deux sièges.

| Véhicule | Longueur | Masse | Particularités |
| --- | --- | --- | --- |
| `cityCar` | 3,75 m | 1 050 kg | citadine à capot court |
| `sedan` | 4,60 m | 1 450 kg | berline trois volumes |
| `suv` | 4,65 m | 1 850 kg | caisse haute, grandes roues |
| `van` | 4,95 m | 2 050 kg | fourgon |

## Mannequins

Chacune des quatre places peut recevoir un mannequin articulé aux masses et dimensions du Hybrid III 50e centile homme (77,7 kg) :
quinze corps rigides reliés au cou, à la colonne, aux épaules, coudes, hanches, genoux et chevilles, avec raideurs et
butées articulaires. Il est porté par l'habitacle calculé par le solveur de structure (siège, plancher, pédalier, volant,
porte, pare-brise), avec l'intrusion mesurée sur le maillage, sans action en retour sur la structure, comme sur un chariot.
À l'arrière, ce que le mannequin rencontre devant lui est le dossier d'un siège avant, et il n'y a pas d'airbag frontal.

Toute place sauf celle du conducteur peut recevoir un enfant : le Hybrid III 6 ans (23,4 kg), sur un rehausseur sous la
ceinture du véhicule, ou le Hybrid III 3 ans (16,2 kg), dans un siège face à la route à harnais cinq points tenu par sa
coque. Un mannequin enfant est le mannequin adulte mis à l'échelle : le tronc par la hauteur assise, les membres par leur
longueur, la tête par sa taille, les masses à celles du mannequin, et les articulations et contacts assouplis en
proportion. Ce n'est pas un modèle distinct du corps d'un enfant.

| Mannequin | Masse | HIC15 | Thorax, 3 ms | Enfoncement thoracique | Cou : traction, compression | Cou : flexion, extension |
| --- | --- | --- | --- | --- | --- | --- |
| `adult`, homme du 50e centile | 77,7 kg | 700 | 60 g | 63 mm | 6806 N, 6160 N | 310 N m, 135 N m |
| `child6`, six ans | 23,4 kg | 700 | 60 g | 40 mm | 2800 N, 2800 N | 93 N m, 37 N m |
| `child3`, trois ans | 16,2 kg | 570 | 55 g | 34 mm | 2120 N, 2120 N | 68 N m, 27 N m |

Ce sont les limites et les valeurs d'interception du Nij de la FMVSS 208 pour chaque mannequin. La norme ne fixe pas de
limite aux fémurs d'un enfant. Les courbes de risque sont celles de l'adulte : les critères d'un enfant sont d'abord
ramenés à l'échelle de l'adulte par le rapport des limites, ce qui est une approximation.

Retenues : ceinture trois points (sangle élastique glissant sur l'épaule, le sternum et le bassin, prétensionneur, limiteur
d'effort à 4,5 kN), airbag frontal conducteur ou passager, airbag latéral. Chaque airbag se désactive, siège par siège dans
l'interface, avec `--no-airbag` et `--no-side-airbag` en ligne de commande.

L'airbag frontal est un volume de gaz et non un coussin imposé : un générateur le remplit en 25 à 35 ms, des évents le
vident, et la tête et le thorax qui s'y enfoncent lui prennent du volume, ce qui fait monter sa pression. Cette pression,
sur la surface en contact, est ce qui retient le mannequin : un occupant non ceinturé charge donc davantage le sac et le
trouve plus raide. Le gaz est pris à température constante et le sac comme une boule ; la toile, ses plis et ses sangles
ne sont pas modélisés, pas plus qu'un occupant assis trop près d'un sac encore en cours de déploiement. L'airbag latéral
reste un coussin de raideur fixée. La pression de l'airbag frontal est enregistrée avec les autres voies.

Critères relevés : HIC15, accélération thoracique
sur 3 ms, effort dans les fémurs, Nij, effort de ceinture, avec les limites de la FMVSS 208 et les courbes de risque de la
NHTSA. L'enfoncement thoracique est une estimation tirée des efforts appliqués au thorax, non une mesure.

```sh
build/release/bin/impactsim run --solver lumpedParameter --unbelted --no-airbag --injuries mesures.csv
build/release/bin/impactsim run --passenger adult --rear-left child6 --rear-right child3
```

Avec ce modèle, dans un choc frontal pleine largeur à 50 km/h, l'enfant de six ans ceinturé à l'arrière relève un HIC15
d'environ 150 et un enfoncement thoracique de 32 mm, l'enfant de trois ans dans son harnais un HIC15 d'environ 120 ; non
retenus, tous deux dépassent leurs limites contre le siège de devant.

## Rendu

Le rendu est fait par Vulkan, hors écran : aucune fenêtre n'est ouverte, l'image est relue puis affichée par l'interface ou
écrite dans un fichier. La bibliothèque Vulkan du système est chargée à l'exécution (`libvulkan`, `vulkan-1.dll`, MoltenVK
sur macOS) ; la construction ne demande ni SDK ni pilote, seuls les en-têtes Khronos sont téléchargés. Un pilote logiciel
(lavapipe) suffit, c'est lui qui sert aux tests.

| Vue | Usage |
| --- | --- |
| `wireframe` | fil de fer : toutes les arêtes du maillage et les liaisons |
| `hiddenLine` | maillage à lignes cachées, comme dans un pré-processeur |
| `shaded` | ombrage à facettes, une couleur par pièce |
| `plasticStrain`, `stress`, `deformation` | cartes de couleurs à bandes : déformation plastique, contrainte de von Mises, déplacement par rapport à l'habitacle |
| `xray` | caisse translucide sur la structure et les occupants |
| `realistic` | peinture, vitrages, pneus et bitume texturés, soleil et ombres portées |

```sh
build/release/bin/impactsim render --scenario offsetDeformable --time 0.09 --mode realistic --png choc.png
```

`--sequence <n>` écrit n images du début du choc à l'instant demandé ; `tools/make-animation.py` (qui demande Pillow)
s'en sert pour assembler une animation :

```sh
tools/make-animation.py build/release/bin/impactsim crash.gif
```

La capture animée de l'interface en tête de cette page est enregistrée par `tools/capture-interface.py`, qui pilote un
Firefox sans affichage (il demande Firefox et Pillow) :

```sh
tools/capture-interface.py build/release/bin/impactsim docs/interface.fr.gif --language fr
```

Après modification d'un shader, `tools/compile-shaders.py` (qui demande `glslang`) régénère `src/render/Shaders.inc`.

## Vitrages

Le vitrage de la caisse est fait de panneaux : un pare-brise feuilleté, des vitres latérales et une lunette trempées. Un
panneau se brise quand la structure déforme l'un de ses éléments au-delà de ce que le verre supporte, quand l'obstacle
l'atteint, ou quand son encadrement est déformé ou gauchi au-delà de ce qu'une feuille de verre peut suivre (la limite en
flexion est celle d'une feuille dont la surface atteint la résistance du verre). Les deux derniers critères se lisent sur
les positions des nœuds, et valent donc pour les quatre méthodes.

- **Le verre feuilleté** se fissure et reste sur son intercalaire : les fissures partent de l'endroit où le verre a cédé
  et gagnent, d'une rangée d'éléments par milliseconde, le verre qui est déformé. Les vues réaliste et ombrée le montrent
  craquelé.
- **Le verre trempé** part d'un coup : le panneau entier quitte la structure, qui perd sa raideur, et devient des éclats
  qui gardent la vitesse qu'avait le verre, se dispersent un peu et tombent au sol.

Un mannequin brise aussi le verre, et ne quitte le véhicule que par une ouverture. À côté de lui, la porte le retient
sous la ceinture de caisse et la vitre au-dessus : le verre trempé cède sous un effort de 2 kN, et une fois parti, quel
que soit ce qui l'a brisé, plus rien ne retient la tête sinon un rideau gonflable, que l'encadrement de la vitre tient
tendu. Devant, le pare-brise feuilleté s'enfonce sous la tête, s'étoile autour du point d'impact, et se déchire après
14 cm d'enfoncement : ce qui suit passe par le trou. Un corps sorti rencontre le sol et l'obstacle. Les résultats donnent
la part de la masse du mannequin qui est hors du véhicule, en éjection partielle ou complète. Avec ce modèle, un
conducteur non ceinturé étoile le pare-brise à 50 km/h et le déchire vers 100 km/h, et contre un poteau un conducteur
ceinturé sans rideau passe la tête par la vitre et heurte le poteau.

`impactsim run` indique les panneaux brisés et à quel instant ; l'interface les liste sous les chiffres de la structure.
La quantité de verre brisé dépend de la méthode, chacune donnant sa raideur au pavillon : les éléments finis gardent
l'habitacle rigide et brisent peu de verre en choc frontal, là où les modèles masses-liaisons et par positions en brisent
la plus grande partie.

## Deux véhicules

`vehicleToVehicle` lance deux véhicules l'un contre l'autre : n'importe lequel des quatre contre n'importe quel autre,
chacun à sa vitesse, avec un recouvrement total ou partiel (les côtés conducteur se rencontrent), et chacun avec sa
propre attitude (voir plus bas).

```sh
build/release/bin/impactsim run --scenario vehicleToVehicle --vehicle cityCar --opponent suv --speed 50 --opponent-speed 30
```

Chaque véhicule a son propre solveur. Les deux se rencontrent sur une surface rigide située à mi-chemin entre leurs deux
faces avant, que chacun voit comme un obstacle. Cette surface est relevée une fois, avant le choc, selon la direction du
mouvement : là où les deux véhicules présentent une face, elle passe à mi-distance des deux peaux ; là où un seul en
présente une, il n'y a rien. Deux faces en miroir donnent un plan ; un nez relevé donne une rampe qui recule au-dessus
du capot du véhicule le plus bas, et sur laquelle le premier monte. La surface est légère et se déplace le long de la
trajectoire selon la différence des deux réactions, de sorte que les véhicules échangent leur quantité de mouvement à
travers elle. Chaque structure est calculée dans le repère de cette surface, où son obstacle est immobile, avec la force
d'inertie du repère appliquée à chaque nœud. Le bilan donne, pour les deux véhicules, la variation de vitesse, le pic de
décélération et l'écrasement, ainsi que la conservation de la quantité de mouvement et de l'énergie.

Deux véhicules identiques à la même vitesse donnent ce que donne un seul contre un mur rigide, et les variations de
vitesse sont dans le rapport inverse des masses : les tests vérifient les deux, avec chacune des quatre méthodes. Les
mannequins sont dans le premier véhicule uniquement.

## Attitude des véhicules

Chaque véhicule peut recevoir deux angles avant le choc, dans tous les scénarios :

- un **azimut**, de -45 à 45 degrés : le véhicule est tourné autour de la verticale par rapport à la trajectoire qu'il
  continue de suivre, nez vers la gauche si l'angle est positif, comme un véhicule en dérapage ;
- une **élévation**, de -10 à 15 degrés : son nez est relevé autour des roues arrière si elle est positive, comme sur une
  bosse, ou plonge autour des roues avant si elle est négative, comme sous un freinage appuyé. La vitesse reste
  horizontale.

```sh
build/release/bin/impactsim run --scenario vehicleToVehicle --elevation 8 --opponent-elevation -3
build/release/bin/impactsim run --scenario fullWidthFrontal --azimuth 20
```

Avec l'élévation, un véhicule passe au-dessus de l'autre : le nez relevé franchit le capot de l'adversaire et le remonte
jusqu'au pare-brise, que le modèle de vitrage brise alors. Avec la méthode masses-ressorts, deux berlines à 50 km/h
chacune relèvent 46 g et 369 mm d'écrasement à plat ; avec un nez relevé de 8 degrés, ce véhicule relève 28 g, met deux
fois plus de temps à s'arrêter et parcourt 0,71 m après le contact, sur son adversaire. Le modèle à masses concentrées, qui
ne connaît qu'une direction, écrase chaque colonne de la structure à partir du moment où l'obstacle l'atteint, de sorte
qu'il montre lui aussi ce qui passe au-dessus et ce qui est retenu.

Ce que cela laisse de côté : la surface garde la forme qu'elle avait avant le choc et ne suit pas les structures qui se
plient ; elle ne se déplace que le long de la trajectoire, si bien que les véhicules échangent leur quantité de mouvement
dans cette direction et non latéralement ni verticalement (ce que l'un appuie sur l'autre est repris par la surface, non
par la suspension du véhicule du dessous) ; et une partie d'un véhicule qui dépasse le bord de la surface ne rencontre
rien de l'autre. Un longeron de l'un qui pénètre entre ceux de l'autre n'est pas modélisé non plus.

## Interface

![L'interface d'ImpactSim : choc frontal décalé d'un SUV, mannequins et critères lésionnels](docs/interface.jpg)

L'exécutable sert l'interface sur `127.0.0.1` avec WebFront et l'ouvre dans une fenêtre qui lui est propre : WebView2 sous
Windows, WKWebView sous macOS, WebKitGTK 6.0 sous Linux (paquet `libwebkitgtk-6.0-dev` à la construction). `--browser`
l'ouvre dans le navigateur du système, `--serve` la sert sans rien ouvrir, `--port <n>` choisit le port. Sans moteur de
fenêtre à la construction, ou sans affichage à l'exécution, le navigateur du système prend le relais et le programme le
dit. La page ne calcule rien : elle choisit l'essai, tient l'horloge de la
lecture et demande une image à la fois par le pont de WebFront (`view.render`), ce qui règle le débit sur ce que la
machine sait dessiner. Le calcul tourne sur un fil d'exécution, le rendu sur un autre ; les images entre deux instants
enregistrés (un par milliseconde) sont interpolées.

`Host.cpp` est la seule unité qui inclut WebFront ; elle est compilée sans les modules et voit le moteur par un en-tête
ordinaire, `Backend.hpp`. Pour travailler sur l'interface sans recompiler : `impactsim ui --ui ui` sert les fichiers du
répertoire `ui` devant ceux qui sont embarqués.

## Limites connues

- Aucun modèle n'est recalé sur un essai : géométries génériques, matériaux nominaux, pas de points de soudure ni de
  rupture des assemblages.
- Pour garder un pas de temps raisonnable, les solveurs explicites alourdissent les plus petits éléments ; la part de
  masse ajoutée est affichée avec les résultats.
- Un mannequin enfant est le modèle adulte mis à l'échelle, avec des dispositifs de retenue nominaux fixés rigidement
  au véhicule : pas de jeu ISOFIX, pas de sangle supérieure, pas de mauvaise installation, pas de siège dos à la route.
- Les mannequins ne se heurtent pas entre eux, et celui qui traverse le véhicule ne rencontre rien du côté opposé.
- Les mannequins suivent l'habitacle sans agir sur lui. L'enfoncement thoracique est estimé à partir des efforts, non
  mesuré sur une cage déformable. Les critères sont ceux d'un choc frontal : en choc latéral ils ne sont pas pertinents.
- L'intrusion en choc latéral contre poteau est probablement surestimée.
- Le verre se brise sur des critères de déformation, non de contrainte sur un défaut : l'instant de rupture d'un panneau
  est indicatif. Les éclats sont dessinés plus gros que ceux d'une vraie vitre, ne heurtent que le sol et traversent le
  véhicule en tombant.
- Une vitre brisée par un mannequin ne l'est que pour l'image et pour ce mannequin : la structure, calculée d'abord,
  garde sa raideur, et l'autre mannequin la trouve encore entière. Chaque mannequin connaît la vitre à côté de lui et le
  pare-brise ; il ne peut pas sortir par une autre ouverture, et le véhicule adverse n'est pas un obstacle pour un corps
  sorti.
- Deux véhicules se rencontrent sur une surface rigide tracée avant le choc à mi-chemin de leurs faces avant : elle
  permet à l'un de monter sur l'autre, mais ne suit pas les structures qui se plient, ne transmet la quantité de
  mouvement que le long de la trajectoire, et laisse de côté l'imbrication des structures. Les véhicules roulent l'un
  vers l'autre sur une même ligne : pas de choc de côté ni par l'arrière. Pas de mannequins dans le véhicule adverse.
  Dans l'interface, la caméra qui suit le véhicule suit le premier.
- Sous Windows et macOS, l'intégration continue compile et teste le calcul, mais n'exécute pas le rendu et n'ouvre pas
  la fenêtre (pas de pilote Vulkan sur ses machines) ; les deux sont exercés sous Linux, avec le pilote logiciel
  lavapipe et WebKitGTK sous un affichage virtuel.

## Licence

Apache-2.0, voir [LICENSE](LICENSE).
