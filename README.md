# ImpactSim

Simulation open source de chocs de véhicules, en C++23 avec modules.

> Le projet se construit par jalons, chacun dans sa demande de fusion. Ce fichier s'étoffe à chaque jalon.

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
| `src/app` | l'exécutable `impactsim` |
| `tests` | suites de tests, sans bibliothèque tierce |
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

## Licence

Apache-2.0, voir [LICENSE](LICENSE).
