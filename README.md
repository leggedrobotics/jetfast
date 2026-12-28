# JetFast: Online LiDAR–RGB Gaussian Mapping for Outdoor Robotics

Turcan Tuna<sup>1,\*</sup>, Elliot Irving<sup>1,\*</sup>, Maximum Wilder-Smith<sup>1</sup>, Vaishakh Patil<sup>1</sup>, Luca Carlone<sup>2</sup>, Marco Hutter<sup>1</sup>, Lukas Rosenberger Schmid<sup>2,3,†</sup>, Cesar Cadena<sup>1,†</sup>

<sup>1</sup> Robotic Systems Lab, ETH Zürich &nbsp; <sup>2</sup> LIDS, Massachusetts Institute of Technology &nbsp; <sup>3</sup> University of Technology Nuremberg<br>
<sup>\*</sup> Equal contribution &nbsp; <sup>†</sup> Shared senior authorship

**[Project page](https://leggedrobotics.github.io/jetfast/)** | **[Poster](docs/poster/jetfast_poster_A3.pdf)** | Paper and code: coming soon

![JetFast at a glance: from LiDAR returns and images to Gaussians, photorealistic renders, and metric depth. Up to 7 times less time, 9 times less memory, and 13 times lower depth error than the strongest baseline, in real time on a desktop GPU and a Jetson AGX Orin](docs/assets/graphical_abstract.jpg)

## Overview

JetFast is a LiDAR–RGB Gaussian splatting framework that incrementally builds a photorealistic and metrically accurate map from camera images and LiDAR scans, online and on embedded hardware.

- **Epanechnikov rasterization.** A compact kernel matched to the covariance of the projected Gaussian, with a higher alpha cutoff than 3DGS, limits each splat to a small ellipse and shortens every training iteration.
- **Sub-tile binning and view-local optimization.** The backward pass runs only on the 8×8 px sub-tiles that a splat reaches, and each iteration updates only the visible Gaussians, so its cost follows the camera view, not the map.
- **Growth control.** New Gaussians are inserted at LiDAR returns, aligned with the image structure, and map growth is limited by the number of Gaussians per pixel, not by their accumulated opacity.
- **Integrated system and real-world validation.** One complete mapping system for mobile robots, evaluated on handheld, backpack, and legged-robot recordings on an RTX 3090 and onboard a Jetson AGX Orin.

## Results

JetFast was evaluated on 14 sequences, nearly an hour of recordings from six datasets: FAST-LIVO, FAST-LIVO2, R3LIVE, Oxford Spires, GrandTour (ANYmal), and three in-house recordings of an Odin1 sensor on a Unitree B2-W.

- **Onboard.** On a Jetson AGX Orin, JetFast runs in real time on all 14 sequences, in the same configuration as on an RTX 3090, whereas GS-LIVO falls behind on 10. A lighter profile does the same and leaves a third to half of the GPU free.
- **Against Gaussian-LIC2** on an RTX 3090, JetFast achieves on-par or better visual quality, the best perceptual similarity (LPIPS) on every sequence, and up to 13-fold lower depth error. It runs in real time, whereas Gaussian-LIC2 needs up to 7 times the data duration, 4.5 to 9 times the memory, and up to 8 times as many Gaussians.

![JetFast compared with Gaussian-LIC2, GS-LIVM, and GS-LIVO on a recording from a wheeled-legged quadruped](docs/assets/teaser.png)

*A held-out view of the Pallets recording (Odin1 on a Unitree B2-W). Top: renders and their LPIPS. Middle: rendered depth and its L1 error. Bottom: values over the whole recording, for JetFast on an RTX 3090 and onboard a Jetson AGX Orin, and for the baselines on the RTX 3090.*

The project page shows every result, side-by-side renders of all 14 evaluations, and the robot deployments.

## Rendering JetFast maps with gsplat

JetFast rasterizes each splat with the Epanechnikov profile K(q) = max(1 − q/6, 0), an alpha cutoff of 0.02, and an alpha clamp of 0.99, where 3DGS uses the Gaussian profile exp(−q/2), a cutoff of 1/255, and a clamp of 0.999.
A standard 3DGS rasterizer therefore renders a JetFast map only approximately.
The patch [`docs/patches/gsplat-1.5.3_jetfast_kernel.patch`](docs/patches/gsplat-1.5.3_jetfast_kernel.patch) changes the profile, the cutoff, the clamp, and the footprint extent in [gsplat](https://github.com/nerfstudio-project/gsplat) 1.5.3, after which gsplat renders JetFast maps as JetFast does:

```diff
--- a/gsplat/cuda/include/Common.h
+++ b/gsplat/cuda/include/Common.h
@@ -52,5 +52,8 @@
 
 #define N_THREADS_PACKED 256
 #define ALPHA_THRESHOLD (1.f / 255.f)
+// JetFast maps (PLY header "comment jetfast_raster_kernel epanechnikov_2d"): alpha cutoff and clamp of the JetFast rasterizer
+#define JETFAST_ALPHA_CUTOFF 0.02f
+#define JETFAST_ALPHA_MAX 0.99f
 
 } // namespace gsplat
\ No newline at end of file
--- a/gsplat/cuda/csrc/RasterizeToPixels3DGSFwd.cu
+++ b/gsplat/cuda/csrc/RasterizeToPixels3DGSFwd.cu
@@ -145,8 +145,9 @@
             const float sigma = 0.5f * (conic.x * delta.x * delta.x +
                                         conic.z * delta.y * delta.y) +
                                 conic.y * delta.x * delta.y;
-            float alpha = min(0.999f, opac * __expf(-sigma));
-            if (sigma < 0.f || alpha < ALPHA_THRESHOLD) {
+            // JetFast maps: Epanechnikov footprint K_E(q) = max(1 - q/6, 0) with q = 2 sigma
+            float alpha = min(JETFAST_ALPHA_MAX, opac * fmaxf(0.f, 1.f - sigma / 3.f));
+            if (sigma < 0.f || alpha < JETFAST_ALPHA_CUTOFF) {
                 continue;
             }
 
--- a/gsplat/cuda/csrc/ProjectionEWA3DGSFused.cu
+++ b/gsplat/cuda/csrc/ProjectionEWA3DGSFused.cu
@@ -161,21 +161,20 @@
     // compute the inverse of the 2d covariance
     mat2 covar2d_inv = glm::inverse(covar2d);
 
-    float extend = 3.33f;
+    // JetFast maps: the footprint ends at q = 6 (1 - cutoff / a) for the effective peak a
+    float extend = 2.449489743f;
     if (opacities != nullptr) {
         float opacity = opacities[bid * N + gid];
         if (compensations != nullptr) {
             // we assume compensation term will be applied later on.
             opacity *= compensation;
         }
-        if (opacity < ALPHA_THRESHOLD) {
+        if (opacity < JETFAST_ALPHA_CUTOFF) {
             radii[idx * 2] = 0;
             radii[idx * 2 + 1] = 0;
             return;
         }
-        // Compute opacity-aware bounding box.
-        // https://arxiv.org/pdf/2402.00525 Section B.2
-        extend = min(extend, sqrt(2.0f * __logf(opacity / ALPHA_THRESHOLD)));
+        extend = sqrtf(6.f * (1.f - JETFAST_ALPHA_CUTOFF / opacity));
     }
 
     // compute tight rectangular bounding box (non differentiable)
```

Apply it to the gsplat 1.5.3 source and rebuild:

```bash
git clone --branch v1.5.3 https://github.com/nerfstudio-project/gsplat.git
cd gsplat
git apply /path/to/jetfast/docs/patches/gsplat-1.5.3_jetfast_kernel.patch
pip install -e .
```

When rendering a JetFast map with the patched gsplat:

- Use `rasterize_mode="antialiased"`, as JetFast compensates the opacity for the low-pass dilation.
- Render on a black background.
- Add half a pixel to the principal point (`cx + 0.5`, `cy + 0.5`). JetFast places pixel `i` on the ray with `fx * X / Z + cx = i` (the OpenCV convention), whereas gsplat places it at `i + 0.5`.
- The renders of the evaluation also apply the per-keyframe exposure calibration of JetFast, which gsplat does not.

## Code

The code and the in-house Odin1 datasets will be released in this repository, the code in `code/`.

## Poster

[![JetFast poster](docs/poster/jetfast_poster_A3_preview.jpg)](docs/poster/jetfast_poster_A3.pdf)

A3 poster: [PDF](docs/poster/jetfast_poster_A3.pdf).

## Repository layout

| Path | Content |
| --- | --- |
| `code/` | JetFast code (coming soon) |
| `docs/webpage/` | Project page, published with GitHub Pages on every push to `main` that changes it |
| `docs/poster/` | A3 poster (PDF) and its preview |
| `docs/patches/` | Patch that lets gsplat render JetFast maps |
| `docs/assets/` | Images of this README |

## Citation

```bibtex
@misc{tuna2026jetfast,
  title  = {{JetFast}: Online {LiDAR}--{RGB} {Gaussian} Mapping for Outdoor Robotics},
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
