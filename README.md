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
| `src/app` | l'exécutable `impactsim` |
| `tests` | suites de tests, sans bibliothèque tierce |
| `cmake` | `import std;`, cache de compilation, avertissements |

## Licence

Apache-2.0, voir [LICENSE](LICENSE).
