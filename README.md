# SoloXR: Streamlined XR Teleoperation for Humanoid Data Collection

Matteo Calabria, Marvin Lichtsteiner, Hao Zhu, Jorge Peña-Queralta
Centre for Artificial Intelligence (CAI), ZHAW, and SteelcoBelimed AG, Switzerland

[Project page](https://zhaw-ema.github.io/soloxr-page/) · [Paper on arXiv](https://arxiv.org/abs/2612.21978)

SoloXR lets a single operator collect robot demonstrations on a Unitree G1 humanoid from an XR headset, with no second operator at a keyboard. Teleoperation commands come from the headset (controller buttons, or head gestures under hand tracking), relative wrists let the operator look around and pause without moving the arms, and after every episode a collision-aware reset plans both arms back to a fixed ready pose around the table. Against Unitree's stock XR-Teleoperate, it collects data 2.1 times faster with 4.3 times less person-time and 3.3 times less storage, and its resets were collision-free across all 900 real-world episodes. Teleoperation, reset planning, and recording all run on the robot's onboard computer, so the headset, connected over Wi-Fi, is the only other device.

## Citation

If you use SoloXR, compare against it, or build on it, please cite the paper:

```bibtex
@misc{calabria2026soloxr,
  title  = {{SoloXR}: Streamlined {XR} Teleoperation for Humanoid Data Collection},
  author = {Calabria, Matteo and Lichtsteiner, Marvin and Zhu, Hao and Pe{\~n}a-Queralta, Jorge},
  year   = {2026},
  eprint = {2612.21978},
  archivePrefix = {arXiv}
}
```

## Project page

`docs/` holds the project page, served by GitHub Pages: static files with no build step. Its interactive replays run the recorded joint angles in [mjswan](https://github.com/ttktjmt/mjswan) (MuJoCo in WebAssembly with three.js). Third-party parts keep their licenses: mjswan (Apache-2.0, `docs/sim/vendor/mjswan/`), the Unitree G1 model from MuJoCo Menagerie and the AgileX Pika gripper model (BSD 3-Clause, `docs/sim/data/licenses/`), the Geist fonts (SIL Open Font License, `docs/fonts/OFL.txt`), and the arXiv icon from Academicons (SIL Open Font License).

## Acknowledgement

This work was conducted as part of "Humanoid Robots for Cleaning and Sterilization of Medical Equipment" (project no. 134.504 IP-ICT), an innovation project supported by Innosuisse.
