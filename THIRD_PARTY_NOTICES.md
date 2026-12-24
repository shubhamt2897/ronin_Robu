# Third-party parts

These parts are not covered by the Ronin [LICENSE](LICENSE). They stay under the Apache License 2.0
([full text](LICENSES/Apache-2.0.txt)).

| Source | What is used here | Changed? |
|---|---|---|
| SO-101 arm, TheRobotStudio / SO-ARM100 | `ronin_stacks/v0.7.3r/meshes/*so101*.stl` and `sts3215*.stl`, and the limb links and joints in the original MJCF and URDF files | left arms are mirrored copies |
| SO-101 arm, TheRobotStudio / SO-ARM100 | In `ronin_stacks/v0.8` and later: shoulder brackets, upper arms, forearms, wrists and thighs, which start from the SO-101 parts | yes: spring posts, fittings and mirrored copies |
| MuJoCo Menagerie `robotstudio_so101`, Google DeepMind | Collision shapes of the limbs in the original `*_scene.xml`, `*_collision.urdf` and `mjlab/` files | left limbs are mirrored |

Product names such as Feetech, Raspberry Pi and Waveshare belong to their owners.
