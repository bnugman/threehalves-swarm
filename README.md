# `threehalves-swarm`

Playful gaits, boids herd exploration, and Rust + Genesis physics control for the **Threehalves V12** centaur robot.

## Live Demo (GitHub Pages)

**[Play the Three.js Grassy Hills Boids & Gait Explorer →](https://bnugman.github.io/threehalves-swarm/)**

- **Boids Swarm:** Configurable herd of `1–30` Threehalves (default `10`) flocking over rolling grassy hills with separation, alignment, cohesion, and shepherd-follow.
- **9 Selectable Gaits** (dropdown or keys `1`–`9`):
  - *Traditional Horse Gaits:* Walk, Trot, Pace, Canter (Right Lead), Gallop (Transverse + Flight), Tölt (Icelandic 4-Beat Amble), Passage (Dressage High-Step)
  - *Satirical & Comedy Gaits:* **Ministry of Silly Walks (Centaur Edition)**, **Play Bow & Tippy-Taps**
- **Real URDF + Analytical 3-DOF Leg IK:** Renders the upstream Threehalves V12 URDF and 33 visual meshes with exact closed-form leg IK, URDF joint limits, and all 4 `torso_pitch` 4-bar mimic joints.

## Local Run

```bash
python3 web/serve.py --port 8088
# open http://127.0.0.1:8088/
```

## Attribution & License

- Threehalves V12 CAD/URDF/mesh assets are loaded directly from [SatyressRobotics/Public](https://github.com/SatyressRobotics/Public) (commit `7be5524`) under **CC BY-NC-SA 4.0**.
- Original code in this repository is licensed under **CC BY-NC-SA 4.0** (matching the upstream ShareAlike requirement for derivative robot configurations/assets).
