# Patch Melodee 1.1.0 : le plugin choisit sa clé

Melodee 1.1.0 règle la clé d'un effet plugin sur sa page **SIDECHAIN** (K1 KEY : Off, Track 1-16, Bus A-D). Un plugin
qui dessine sa propre page (comme ZTM KontrolEQ8) occupe tout l'écran : la molette, le poussoir et +/- sont à lui, et la
page SIDECHAIN de Melodee est peu pratique à atteindre. Ce petit patch ajoute l'extension d'hôte
`sample.sidechain-host/1` : le plugin dit « ma clé est Track 3 », et Melodee règle la clé de l'emplacement d'effet comme
le fait sa page SIDECHAIN (même réglage, même enregistrement dans le projet, même moteur). **Le moteur (`ellic-core`)
n'est pas touché.**

## Appliquer

```sh
cd melodee-sample                        # la version 1.1.0
git apply /chemin/vers/melodee-patches/melodee-sample-1.1.0.patch
./build.sh
```

Fichiers : `plugin/sample_sidechain.h` (nouveau), `plugin/clap_instance.{h,cpp}` (l'extension et la demande en
attente), `plugin/plugin_rack.{h,cpp}` (`take_key_requests`), `shell/plugin_jobs.cpp` (le shell règle la clé),
`docs/PLUGIN_KEY.md`, `CHANGELOG.md`. Environ 70 lignes.

## Ce qui est vérifié, et ce qui ne l'est pas

Le patch s'applique à l'archive 1.1.0 fournie, et tous les noms qu'il emploie (`set_effect_key`, `PluginStatus::Ready`,
`plugin_effect_kind`, `EffectSlot::key`…) ont été vérifiés dans le code. **Je n'ai pas pu le compiler** (il dépend de JUCE
et de `base/`) **ni l'essayer sur une MPC** : `./build.sh` est la première vérification. Côté plugin, la demande est
testée : le plugin appelle bien `set_key` avec la bonne clé (Track 3, Bus B, Off), et seulement quand l'utilisateur
l'a réglée.

Sans ce patch, le plugin marche : on règle la clé sur la page SIDECHAIN de Melodee.
