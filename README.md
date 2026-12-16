# JetFast: Online LiDAR–RGB Gaussian Mapping for Mobile Robotics

Turcan Tuna<sup>1,\*</sup>, Elliot Irving<sup>1,\*</sup>, Maximum Wilder-Smith<sup>1</sup>, Vaishakh Patil<sup>1</sup>, Luca Carlone<sup>2</sup>, Marco Hutter<sup>1</sup>, Lukas Rosenberger Schmid<sup>2,3,†</sup>, Cesar Cadena<sup>1,†</sup>

<sup>1</sup> Robotic Systems Lab, ETH Zürich &nbsp; <sup>2</sup> LIDS, Massachusetts Institute of Technology &nbsp; <sup>3</sup> University of Technology Nuremberg<br>
<sup>\*</sup> Equal contribution &nbsp; <sup>†</sup> Shared senior authorship

**[Project page](https://leggedrobotics.github.io/jetfast/)** | **[Poster](poster/jetfast_poster_A3.pdf)** | Paper and code: coming soon

![JetFast compared with Gaussian-LIC2, GS-LIVM, and GS-LIVO on a recording from a wheeled-legged quadruped](assets/teaser.png)

*A held-out view of the Pallets recording (Odin1 on a Unitree B2-W). Top: renders and their LPIPS. Middle: rendered depth and its L1 error. Bottom: values over the whole recording, for JetFast on an RTX 3090 and onboard a Jetson AGX Orin, and for the baselines on the RTX 3090.*

## Overview

JetFast is a LiDAR–RGB Gaussian splatting framework that incrementally builds a photorealistic and metrically accurate map from camera images and LiDAR scans, online and on embedded hardware.

- **Epanechnikov rasterization.** A compact kernel matched to the covariance of the projected Gaussian, with a higher alpha cutoff than 3DGS, limits each splat to a small ellipse and shortens every training iteration.
- **Sub-tile binning and view-local optimization.** The backward pass runs only on the 8×8 px sub-tiles that a splat reaches, and each iteration updates only the visible Gaussians, so its cost follows the camera view, not the map.
- **Growth control.** New Gaussians are inserted at LiDAR returns, aligned with the image structure, and map growth is limited by the number of Gaussians per pixel, not by their accumulated opacity.
- **Integrated system and real-world validation.** One complete mapping system for mobile robots, evaluated on handheld, backpack, and legged-robot recordings on an RTX 3090 and onboard a Jetson AGX Orin.

## Results

JetFast was evaluated on 14 sequences, nearly an hour of recordings from six datasets: FAST-LIVO, FAST-LIVO2, R3LIVE, Oxford Spires, GrandTour (ANYmal), and three in-house recordings of an Odin1 sensor on a Unitree B2-W.

- **Onboard.** On a Jetson AGX Orin, JetFast processes all 14 sequences without queuing measurements, whereas GS-LIVO falls behind on 10. A lighter profile does the same and leaves a third to half of the GPU free.
- **Against Gaussian-LIC2** on an RTX 3090, JetFast achieves on-par or better visual quality, the best perceptual similarity (LPIPS) on every sequence, and up to 13-fold lower depth error. It runs in real time, whereas Gaussian-LIC2 needs up to 7 times the data duration, 4.5 to 9 times the memory, and up to 8 times as many Gaussians.

The project page shows every result, side-by-side renders of all 14 evaluations, and the robot deployments.

## Code

The code and the in-house Odin1 datasets will be released in this repository.

## Poster

[![JetFast poster](poster/jetfast_poster_A3_preview.jpg)](poster/jetfast_poster_A3.pdf)

A3 poster: [PDF](poster/jetfast_poster_A3.pdf).

## Repository layout

| Path | Content |
| --- | --- |
| `webpage/` | Project page, published with GitHub Pages by `.github/workflows/pages.yml` on every push to `main` that changes it |
| `poster/` | A3 poster (PDF) and its preview |
| `assets/` | Images of this README |

## Citation

```bibtex
@misc{tuna2026jetfast,
  title  = {{JetFast}: Online {LiDAR}--{RGB} {Gaussian} Mapping for Mobile Robotics},
  author = {Tuna, Turcan and Irving, Elliot and Wilder-Smith, Maximum and Patil, Vaishakh and
            Carlone, Luca and Hutter, Marco and Schmid, Lukas Rosenberger and Cadena, Cesar},
  year   = {2026}
}
```

## Acknowledgements

The authors thank the authors of Gaussian-LIC2, GS-LIVM, and GS-LIVO for releasing their code, which made the comparison of this work possible.
This research was supported in part by the Swiss National Science Foundation (SNSF) as part of projects No. 227617 and No. 214489.

## License

BSD 3-Clause, see [LICENSE](LICENSE).
