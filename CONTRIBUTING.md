# Contributing

## One-time setup

```bash
git lfs install                      # textures, models, terrain and HDRIs are stored with Git LFS
git config merge.unityyamlmerge.name "Unity SmartMerge"
git config merge.unityyamlmerge.driver "<Unity editor path>/Data/Tools/UnityYAMLMerge merge -p %O %B %A %A"
```

`ros2-unity-sensors` is pinned from its Git repository in `Packages/manifest.json`. To edit it locally, clone it into
`Packages/com.ros2unity.sensors`; Unity resolves that embedded package in place of the Git dependency. Do not change
the manifest to a machine-specific sibling path.

## Workflow

- Unity 6000.6.11f1. Open the project, then `Assets/Rover/Scenes/Sim.unity`.
- Generated content (`Assets/Rover/Generated`, the rover prefab, the scene) is rebuilt from the `Rover` menu. Change the builders in `Assets/Rover/Scripts/Editor`, not the generated assets.
- Don't edit scripts while the Editor is in Play mode: the domain reload resets the sim.
- Interface changes (topics, frames, messages) go in `docs/INTERFACES.md` first.
- Before pushing: `ros/sim test`, then `ros/sim check --drive` with the sim running.
